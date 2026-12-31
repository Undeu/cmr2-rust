use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
use std::time::Instant;

use winit::application::ApplicationHandler;
use winit::dpi::LogicalSize;
use winit::event::WindowEvent;
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::PhysicalKey;
use winit::window::{Fullscreen, Window, WindowAttributes, WindowId};

use super::gpu::GpuState;
use super::input::{KeyCode, MouseButton};
use super::types::Conf;
use super::{GfxState, with_state_mut};

fn noop_waker() -> Waker {
    unsafe fn clone(_: *const ()) -> RawWaker {
        RawWaker::new(std::ptr::null(), &VTABLE)
    }
    unsafe fn wake(_: *const ()) {}
    unsafe fn wake_by_ref(_: *const ()) {}
    unsafe fn drop_waker(_: *const ()) {}
    static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, wake, wake_by_ref, drop_waker);
    unsafe { Waker::from_raw(RawWaker::new(std::ptr::null(), &VTABLE)) }
}

pub(crate) struct App {
    conf: Conf,
    task: Option<Pin<Box<dyn Future<Output = ()>>>>,
    window: Option<Arc<Window>>,
    window_revealed: bool,
    init_error: Option<Box<dyn std::error::Error>>,
    start_time: Instant,
    last_frame: Instant,
}

impl App {
    pub fn run(conf: Conf, task: Pin<Box<dyn Future<Output = ()>>>) -> crate::Result<()> {
        let event_loop = EventLoop::new()
            .map_err(|err| format!("Création de la boucle winit impossible : {err}"))?;
        event_loop.set_control_flow(ControlFlow::Poll);
        let now = Instant::now();
        let mut app = Self {
            conf,
            task: Some(task),
            window: None,
            window_revealed: false,
            init_error: None,
            start_time: now,
            last_frame: now,
        };
        let _ = event_loop.run_app(&mut app);
        super::clear_state();
        if let Some(error) = app.init_error {
            return Err(error);
        }
        Ok(())
    }

    fn reveal_window(&mut self) {
        if self.window_revealed {
            return;
        }
        self.window_revealed = true;
        if let Some(w) = &self.window {
            w.set_visible(true);
            w.focus_window();
            w.request_redraw();
        }
    }

    fn run_frame(&mut self, event_loop: &ActiveEventLoop) {
        let (phys_w, phys_h) = with_state_mut(|s| (s.phys_width, s.phys_height));
        if phys_w == 0 || phys_h == 0 {
            if !self.window_revealed {
                self.reveal_window();
            }
            return;
        }
        let now = Instant::now();
        let dt = (now - self.last_frame).as_secs_f32().clamp(0.0001, 0.25);
        self.last_frame = now;
        let elapsed = (now - self.start_time).as_secs_f64();
        with_state_mut(|s| {
            s.time = elapsed;
            s.frame_time = dt;
        });

        // Poll the coroutine WITHOUT holding any RefCell borrow on GfxState.
        let poll_start = Instant::now();
        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);
        let finished = if let Some(task) = self.task.as_mut() {
            matches!(task.as_mut().poll(&mut cx), Poll::Ready(()))
        } else {
            true
        };
        let poll_ms = poll_start.elapsed().as_secs_f64() * 1000.0;

        if finished {
            self.task = None;
            event_loop.exit();
            return;
        }

        let _ = super::perf_ui::tick_and_draw();

        #[cfg(not(feature = "demo"))]
        let review_exit = super::perf_ui::maybe_capture_review(|| {
            with_state_mut(|s| s.gpu.readback_screen())
        });
        #[cfg(feature = "demo")]
        let review_exit = false;

        let (flush_submit_ms, present_wait_ms) = with_state_mut(|s| {
            let timing = s.gpu.present();
            s.input.end_frame();
            timing
        });
        let frame_total_ms = now.elapsed().as_secs_f64() * 1000.0;
        super::perf_ui::finish_frame(frame_total_ms, poll_ms, flush_submit_ms, present_wait_ms);

        if review_exit {
            self.task = None;
            event_loop.exit();
            return;
        }

        if !self.window_revealed {
            self.reveal_window();
        }
    }
}

impl ApplicationHandler for App {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        // Keep the window hidden until the first rendered frame is presented so
        // DWM never shows an unpainted white rectangle during startup/fullscreen setup.
        let mut attrs = WindowAttributes::default()
            .with_title(self.conf.window_title.clone())
            .with_inner_size(LogicalSize::new(
                self.conf.window_width.max(1) as f64,
                self.conf.window_height.max(1) as f64,
            ))
            .with_resizable(self.conf.window_resizable)
            .with_visible(false);
        if self.conf.fullscreen {
            attrs = attrs.with_fullscreen(Some(Fullscreen::Borderless(None)));
        }
        let window = match event_loop.create_window(attrs) {
            Ok(window) => Arc::new(window),
            Err(err) => {
                self.init_error =
                    Some(format!("Création de fenêtre winit impossible : {err}").into());
                event_loop.exit();
                return;
            }
        };
        let scale = window.scale_factor() as f32;
        let phys = window.inner_size();
        let gpu = match GpuState::new(window.clone(), self.conf.sample_count, self.conf.hdr) {
            Ok(gpu) => gpu,
            Err(err) => {
                self.init_error = Some(err);
                event_loop.exit();
                return;
            }
        };
        super::init_state(GfxState::new(window.clone(), gpu, phys.width, phys.height, scale));
        self.window = Some(window);
        self.start_time = Instant::now();
        self.last_frame = self.start_time;
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => {
                let prevent = with_state_mut(|s| {
                    s.quit_requested = true;
                    s.prevent_quit
                });
                if !prevent {
                    event_loop.exit();
                }
            }
            WindowEvent::Resized(size) => {
                with_state_mut(|s| {
                    s.on_resized(size.width, size.height);
                });
                if size.width == 0 || size.height == 0 {
                    event_loop.set_control_flow(ControlFlow::Wait);
                } else {
                    event_loop.set_control_flow(ControlFlow::Poll);
                    if let Some(w) = &self.window {
                        w.request_redraw();
                    }
                }
            }
            WindowEvent::ScaleFactorChanged { scale_factor, .. } => {
                with_state_mut(|s| {
                    s.scale_factor = scale_factor as f32;
                });
            }
            WindowEvent::Focused(false) => {
                with_state_mut(|s| s.input.clear_on_focus_loss());
            }
            WindowEvent::KeyboardInput { event, .. } => {
                with_state_mut(|s| {
                    if let PhysicalKey::Code(code) = event.physical_key
                        && let Some(key) = KeyCode::from_winit(code)
                    {
                        s.input.on_key(key, event.state, event.repeat);
                    }
                    if event.state == winit::event::ElementState::Pressed
                        && let Some(text) = &event.text
                    {
                        s.input.on_text(text.as_str());
                    }
                });
            }
            WindowEvent::CursorMoved { position, .. } => {
                with_state_mut(|s| {
                    let scale = s.scale_factor.max(0.01);
                    s.input
                        .on_cursor_moved(position.x as f32 / scale, position.y as f32 / scale);
                });
            }
            WindowEvent::MouseInput { state, button, .. } => {
                if let Some(btn) = MouseButton::from_winit(button) {
                    with_state_mut(|s| s.input.on_mouse_button(btn, state));
                }
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let (dx, dy) = match delta {
                    winit::event::MouseScrollDelta::LineDelta(x, y) => (x, y),
                    winit::event::MouseScrollDelta::PixelDelta(pos) => {
                        (pos.x as f32 / 40.0, pos.y as f32 / 40.0)
                    }
                };
                with_state_mut(|s| s.input.on_mouse_wheel(dx, dy));
            }
            WindowEvent::RedrawRequested => {
                self.run_frame(event_loop);
            }
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        if !self.window_revealed && self.window.is_some() {
            // Win32 never dispatches WM_PAINT to a hidden window, so drive frame 1
            // directly here after initial Resized/ScaleFactorChanged events settle.
            self.run_frame(event_loop);
            return;
        }
        if let Some(w) = &self.window {
            let (pw, ph) = with_state_mut(|s| (s.phys_width, s.phys_height));
            if pw > 0 && ph > 0 {
                w.request_redraw();
            }
        }
    }
}
