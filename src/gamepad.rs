use glam::{Vec2, vec2};
use sdl3::{
    EventPump, GamepadSubsystem, HapticSubsystem, JoystickSubsystem, Sdl,
    event::Event,
    gamepad::{Axis, Gamepad},
    haptic::Haptic,
    joystick::{Joystick, JoystickId},
};
use serde::{Deserialize, Serialize};

pub use sdl3::gamepad::Button;

pub const PAD_BIND_BUTTONS: [Button; 14] = BUTTONS;

pub fn button_name(button: Button) -> &'static str {
    match button {
        Button::South => "South",
        Button::East => "East",
        Button::West => "West",
        Button::North => "North",
        Button::Start => "Start",
        Button::LeftShoulder => "LeftShoulder",
        Button::RightShoulder => "RightShoulder",
        Button::RightStick => "RightStick",
        Button::DPadLeft => "DPadLeft",
        Button::DPadRight => "DPadRight",
        Button::DPadUp => "DPadUp",
        Button::DPadDown => "DPadDown",
        Button::Back => "Back",
        Button::Touchpad => "Touchpad",
        _ => "Unknown",
    }
}

pub fn button_from_name(name: &str) -> Option<Button> {
    BUTTONS.into_iter().find(|&b| button_name(b) == name)
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct WheelConfig {
    pub enabled: bool,
    pub ffb_gain: f32,
    pub steer_axis: u8,
    pub throttle_axis: u8,
    pub brake_axis: u8,
    pub invert_pedals: bool,
    pub deadzone: f32,
}

impl Default for WheelConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            ffb_gain: 0.7,
            steer_axis: 0,
            throttle_axis: 1,
            brake_axis: 2,
            invert_pedals: true,
            deadzone: 0.01,
        }
    }
}

/// Computes normalized `(low_freq, high_freq)` gamepad rumble intensities in `[0.0, 1.0]`.
pub fn compute_rumble(
    speed_mps: f32,
    surface_roughness: f32,
    slip: f32,
    impact_energy_j: f32,
    intensity: f32,
) -> (f32, f32) {
    let scale = intensity.clamp(0.0, 1.0);
    if scale <= 0.0 {
        return (0.0, 0.0);
    }
    let speed_factor = (speed_mps.abs() / 35.0).clamp(0.0, 1.0);
    let rough = surface_roughness.clamp(0.0, 1.0) * speed_factor;
    let impact = (impact_energy_j / 12_000.0).clamp(0.0, 1.0);
    let slip_factor = slip.clamp(0.0, 1.0) * speed_factor;
    let low = (impact * 0.95 + rough * 0.42).clamp(0.0, 1.0) * scale;
    let high = (impact * 0.65 + rough * 0.55 + slip_factor * 0.35).clamp(0.0, 1.0) * scale;
    (low, high)
}

/// Computes normalized steering-wheel FFB torque in `[-1.0, 1.0]` from road torque, aligning moment, and impacts.
pub fn compute_ffb_torque(
    road_torque: f32,
    aligning_moment: f32,
    impact_energy_j: f32,
    speed_mps: f32,
    gain: f32,
) -> f32 {
    let gain = gain.clamp(0.0, 1.0);
    if gain <= 0.0 {
        return 0.0;
    }
    let speed_scale = (speed_mps.abs() / 4.0).clamp(0.15, 1.0);
    let base = (road_torque * 0.06 + aligning_moment * 0.012) * speed_scale;
    let shock_dir = if road_torque.abs() > 1e-3 {
        road_torque.signum()
    } else if aligning_moment.abs() > 1e-3 {
        aligning_moment.signum()
    } else {
        0.0
    };
    let shock = (impact_energy_j / 15_000.0).clamp(0.0, 0.5) * shock_dir;
    ((base + shock) * gain).clamp(-1.0, 1.0)
}

const MENU_AXES: [(Button, Axis, i16); 4] = [
    (Button::DPadLeft, Axis::LeftX, -1),
    (Button::DPadRight, Axis::LeftX, 1),
    (Button::DPadUp, Axis::LeftY, -1),
    (Button::DPadDown, Axis::LeftY, 1),
];
const BUTTONS: [Button; 14] = [
    Button::South,
    Button::East,
    Button::West,
    Button::North,
    Button::Start,
    Button::LeftShoulder,
    Button::RightShoulder,
    Button::RightStick,
    Button::DPadLeft,
    Button::DPadRight,
    Button::DPadUp,
    Button::DPadDown,
    Button::Back,
    Button::Touchpad,
];

fn bit(button: Button) -> u32 {
    1 << button as u32
}

#[derive(Default)]
pub struct PadInput {
    buttons: u32,
    pressed: u32,
    navigation: u32,
    pub steer: f32,
    pub steering_assist: bool,
    digital_steering: bool,
    pub look: Vec2,
    pub throttle: f32,
    pub brake: f32,
    pub wheel_active: bool,
}

impl PadInput {
    pub fn held(&self, button: Button) -> bool {
        self.buttons & bit(button) != 0
    }

    pub fn pressed(&self, button: Button) -> bool {
        self.pressed & bit(button) != 0
    }

    pub fn first_pressed_button(&self) -> Option<Button> {
        BUTTONS.into_iter().find(|&b| self.pressed(b))
    }

    pub fn navigate(&self, direction: Button) -> bool {
        self.navigation & bit(direction) != 0
    }

    fn read(&mut self, pad: &Gamepad) {
        let buttons = BUTTONS.iter().fold(0, |mask, &button| {
            mask | (u32::from(pad.button(button)) * bit(button))
        });
        self.buttons |= buttons;
        for (direction, axis, sign) in MENU_AXES {
            if buttons & bit(direction) != 0 || i32::from(pad.axis(axis)) * i32::from(sign) > 18_000
            {
                self.navigation |= bit(direction);
            }
        }
        let digital_steer =
            f32::from(pad.button(Button::DPadLeft)) - f32::from(pad.button(Button::DPadRight));
        let analog_steer = analog_steering(pad.axis(Axis::LeftX));
        self.steering_assist |= analog_steer != 0.0;
        if digital_steer != 0.0 {
            if !self.digital_steering {
                self.steer = digital_steer;
            }
            self.digital_steering = true;
        } else if !self.digital_steering && analog_steer.abs() > self.steer.abs() {
            self.steer = analog_steer;
        }
        let stick = vec2(
            f32::from(pad.axis(Axis::RightX)),
            f32::from(pad.axis(Axis::RightY)),
        ) / 32767.0;
        let look = stick.normalize_or_zero() * deadzone(stick.length(), 0.18);
        if look.length_squared() > self.look.length_squared() {
            self.look = look;
        }
        self.throttle = self
            .throttle
            .max(pedal(pad, Axis::TriggerRight, Button::DPadUp));
        self.brake = self
            .brake
            .max(pedal(pad, Axis::TriggerLeft, Button::DPadDown));
    }
}

fn analog_steering(axis: i16) -> f32 {
    -deadzone(f32::from(axis) / 32767.0, 0.15)
}

fn pedal(pad: &Gamepad, axis: Axis, fallback: Button) -> f32 {
    if pad.has_axis(axis) {
        deadzone(f32::from(pad.axis(axis).max(0)) / 32767.0, 0.05)
    } else {
        f32::from(pad.button(fallback))
    }
}

fn deadzone(value: f32, threshold: f32) -> f32 {
    ((value.abs().min(1.0) - threshold).max(0.0) / (1.0 - threshold)) * value.signum()
}

#[derive(Default)]
pub struct Gamepads {
    devices: Option<Devices>,
    initialized: bool,
    skip_polls: u8,
    pending_wheel_config: Option<WheelConfig>,
}

impl Gamepads {
    pub fn new() -> Self {
        let devices = match Devices::new() {
            Ok(devices) => Some(devices),
            Err(error) => {
                eprintln!("Manettes indisponibles : {error}");
                None
            }
        };
        Self {
            devices,
            initialized: true,
            skip_polls: 0,
            pending_wheel_config: None,
        }
    }

    /// Defers SDL3 controller enumeration until after the first rendered frame
    /// so the startup window reveals immediately without blocking on HID probing.
    pub fn new_deferred() -> Self {
        Self {
            devices: None,
            initialized: false,
            skip_polls: 1,
            pending_wheel_config: None,
        }
    }

    fn ensure_initialized(&mut self) {
        if self.initialized {
            return;
        }
        self.initialized = true;
        match Devices::new() {
            Ok(mut devices) => {
                if let Some(cfg) = self.pending_wheel_config.take() {
                    devices.wheel_config = cfg;
                }
                self.devices = Some(devices);
            }
            Err(error) => {
                eprintln!("Manettes indisponibles : {error}");
                self.devices = None;
            }
        }
    }

    pub fn poll(&mut self) -> PadInput {
        if !self.initialized {
            if self.skip_polls > 0 {
                self.skip_polls -= 1;
                return PadInput::default();
            }
            self.ensure_initialized();
        }
        self.devices
            .as_mut()
            .map_or_else(PadInput::default, |devices| devices.poll(focused()))
    }

    pub fn set_wheel_config(&mut self, config: WheelConfig) {
        if let Some(devices) = &mut self.devices {
            devices.wheel_config = config;
        } else {
            self.pending_wheel_config = Some(config);
        }
    }

    pub fn set_rumble(&mut self, low: f32, high: f32, duration_ms: u32) {
        if let Some(devices) = &mut self.devices {
            devices.set_rumble(low, high, duration_ms);
        }
    }

    pub fn stop_rumble(&mut self) {
        self.set_rumble(0.0, 0.0, 0);
    }

    pub fn set_ffb(&mut self, torque: f32) {
        if let Some(devices) = &mut self.devices {
            devices.set_ffb(torque);
        }
    }

    pub fn stop_ffb(&mut self) {
        self.set_ffb(0.0);
    }
}

struct HapticWheel {
    haptic: Haptic,
    constant_effect_id: Option<sdl3::sys::haptic::SDL_HapticEffectID>,
}

impl HapticWheel {
    fn open(subsystem: &HapticSubsystem, joystick_id: JoystickId) -> Option<Self> {
        let haptic = subsystem.open_from_joystick_id(joystick_id.into()).ok()?;
        let constant_effect_id = unsafe {
            let features = sdl3::sys::haptic::SDL_GetHapticFeatures(haptic.raw());
            if features & u32::from(sdl3::sys::haptic::SDL_HAPTIC_CONSTANT.0) != 0 {
                let mut effect: sdl3::sys::haptic::SDL_HapticEffect = std::mem::zeroed();
                effect.r#type = sdl3::sys::haptic::SDL_HAPTIC_CONSTANT;
                effect.constant.r#type = sdl3::sys::haptic::SDL_HAPTIC_CONSTANT;
                effect.constant.direction.r#type = sdl3::sys::haptic::SDL_HAPTIC_CARTESIAN;
                effect.constant.direction.dir = [1, 0, 0];
                effect.constant.length = sdl3::sys::haptic::SDL_HAPTIC_INFINITY;
                effect.constant.level = 0;
                let id = sdl3::sys::haptic::SDL_CreateHapticEffect(haptic.raw(), &effect);
                if id.0 >= 0 {
                    let _ = sdl3::sys::haptic::SDL_RunHapticEffect(
                        haptic.raw(),
                        id,
                        sdl3::sys::haptic::SDL_HAPTIC_INFINITY,
                    );
                    Some(id)
                } else {
                    None
                }
            } else {
                None
            }
        };
        Some(Self {
            haptic,
            constant_effect_id,
        })
    }

    fn set_torque(&mut self, torque: f32) {
        let torque = torque.clamp(-1.0, 1.0);
        if let Some(id) = self.constant_effect_id {
            unsafe {
                let mut effect: sdl3::sys::haptic::SDL_HapticEffect = std::mem::zeroed();
                effect.r#type = sdl3::sys::haptic::SDL_HAPTIC_CONSTANT;
                effect.constant.r#type = sdl3::sys::haptic::SDL_HAPTIC_CONSTANT;
                effect.constant.direction.r#type = sdl3::sys::haptic::SDL_HAPTIC_CARTESIAN;
                effect.constant.direction.dir = [1, 0, 0];
                effect.constant.length = sdl3::sys::haptic::SDL_HAPTIC_INFINITY;
                effect.constant.level = (torque * i16::MAX as f32).round() as i16;
                let _ = sdl3::sys::haptic::SDL_UpdateHapticEffect(self.haptic.raw(), id, &effect);
            }
        } else if torque.abs() > 0.02 {
            self.haptic.rumble_play(torque.abs(), 80);
        } else {
            self.haptic.rumble_stop();
        }
    }
}

struct Devices {
    pads: Vec<(JoystickId, Gamepad)>,
    wheels: Vec<(JoystickId, Joystick, Option<HapticWheel>)>,
    events: EventPump,
    gamepads: GamepadSubsystem,
    joysticks: JoystickSubsystem,
    haptic: Option<HapticSubsystem>,
    _sdl: Sdl,
    held: u32,
    directions: u32,
    focused: bool,
    rumble_active: bool,
    ffb_active: bool,
    wheel_config: WheelConfig,
}

impl Devices {
    fn new() -> Result<Self, sdl3::Error> {
        let sdl = sdl3::init()?;
        // SDL only handles controllers, steering wheels, and haptics; winit retains ownership of the window.
        let mut devices = Self {
            pads: Vec::new(),
            wheels: Vec::new(),
            events: sdl.event_pump()?,
            gamepads: sdl.gamepad()?,
            joysticks: sdl.joystick()?,
            haptic: sdl.haptic().ok(),
            _sdl: sdl,
            held: 0,
            directions: 0,
            focused: false,
            rumble_active: false,
            ffb_active: false,
            wheel_config: WheelConfig::default(),
        };
        for id in devices.gamepads.gamepads()? {
            devices.add(id);
        }
        if let Ok(ids) = devices.joysticks.joysticks() {
            for id in ids {
                if !devices.gamepads.is_gamepad(id) {
                    devices.add(id);
                }
            }
        }
        Ok(devices)
    }

    fn add(&mut self, id: JoystickId) {
        if !self.gamepads.is_gamepad(id) {
            if self.wheels.iter().any(|(open, _, _)| *open == id) {
                return;
            }
            if let Ok(raw) = self.joysticks.open(id) {
                if raw.num_axes() >= 1 {
                    let haptic = self
                        .haptic
                        .as_ref()
                        .and_then(|sub| HapticWheel::open(sub, id));
                    eprintln!(
                        "Volant / joystick brut détecté : {} ({}, {} axes, FFB={})",
                        raw.name(),
                        raw.guid(),
                        raw.num_axes(),
                        haptic.is_some()
                    );
                    self.wheels.push((id, raw, haptic));
                }
            }
        } else if !self.pads.iter().any(|(open, _)| *open == id) {
            self.wheels.retain(|(open, _, _)| *open != id);
            match self.gamepads.open(id) {
                Ok(pad) => {
                    let name = pad.name().unwrap_or_else(|| "Manette".into());
                    eprintln!(
                        "Manette détectée : {name} ({:?}, {})",
                        pad.r#type(),
                        self.gamepads.guid_for_id(id),
                    );
                    self.pads.push((id, pad));
                }
                Err(error) => eprintln!("Impossible d’ouvrir la manette {id} : {error}"),
            }
        }
    }

    fn set_rumble(&mut self, low: f32, high: f32, duration_ms: u32) {
        let low = low.clamp(0.0, 1.0);
        let high = high.clamp(0.0, 1.0);
        let active = self.focused && (low > 0.005 || high > 0.005) && duration_ms > 0;
        if !active && !self.rumble_active {
            return;
        }
        self.rumble_active = active;
        let lo = if active { (low * 65535.0).round() as u16 } else { 0 };
        let hi = if active { (high * 65535.0).round() as u16 } else { 0 };
        let dur = if active { duration_ms } else { 0 };
        for (_, pad) in &mut self.pads {
            let _ = pad.set_rumble(lo, hi, dur);
        }
    }

    fn set_ffb(&mut self, torque: f32) {
        let active = self.focused && self.wheel_config.enabled && torque.abs() > 0.005;
        if !active && !self.ffb_active {
            return;
        }
        self.ffb_active = active;
        let value = if active { torque } else { 0.0 };
        for (_, _, haptic) in &mut self.wheels {
            if let Some(wheel) = haptic {
                wheel.set_torque(value);
            }
        }
    }

    fn read_wheel(&self, wheel: &Joystick, input: &mut PadInput) {
        if !self.wheel_config.enabled {
            return;
        }
        let cfg = self.wheel_config;
        let axes = wheel.num_axes();
        if u32::from(cfg.steer_axis) < axes
            && let Ok(raw) = wheel.axis(u32::from(cfg.steer_axis))
        {
            let steer = -deadzone(f32::from(raw) / 32767.0, cfg.deadzone.clamp(0.0, 0.2));
            if steer.abs() > input.steer.abs() {
                input.steer = steer;
                input.wheel_active = true;
            }
        }
        let read_pedal = |axis_idx: u8| -> f32 {
            if u32::from(axis_idx) < axes
                && let Ok(raw) = wheel.axis(u32::from(axis_idx))
            {
                let norm = ((f32::from(raw) + 32768.0) / 65535.0).clamp(0.0, 1.0);
                if cfg.invert_pedals { 1.0 - norm } else { norm }
            } else {
                0.0
            }
        };
        if axes >= 3 {
            let throttle = read_pedal(cfg.throttle_axis);
            let brake = read_pedal(cfg.brake_axis);
            if throttle > 0.02 || brake > 0.02 {
                input.wheel_active = true;
            }
            input.throttle = input.throttle.max(throttle);
            input.brake = input.brake.max(brake);
        }
    }

    fn poll(&mut self, focused: bool) -> PadInput {
        while let Some(event) = self.events.poll_event() {
            match event {
                Event::JoyDeviceAdded { which, .. } if !self.gamepads.is_gamepad(which) => {
                    self.add(which);
                }
                Event::JoyDeviceRemoved { which, .. } => {
                    self.wheels.retain(|(id, _, _)| *id != which);
                }
                Event::GamepadAdded { which, .. } => self.add(which),
                Event::GamepadRemoved { which, .. } => self.pads.retain(|(id, _)| *id != which),
                _ => {}
            }
        }
        let mut input = PadInput::default();
        for (_, pad) in &self.pads {
            input.read(pad);
        }
        for (_, wheel, _) in &self.wheels {
            self.read_wheel(wheel, &mut input);
        }
        input.steering_assist &= !input.digital_steering && !input.wheel_active;
        let directions = input.navigation;
        if focused && self.focused {
            input.pressed = input.buttons & !self.held;
            input.navigation &= !self.directions;
        } else {
            input.navigation = 0;
        }
        self.held = input.buttons;
        self.directions = directions;
        self.focused = focused;
        if !focused {
            self.set_rumble(0.0, 0.0, 0);
            self.set_ffb(0.0);
        }
        if focused { input } else { PadInput::default() }
    }
}

#[cfg(windows)]
fn focused() -> bool {
    use windows::Win32::UI::WindowsAndMessaging::{GetForegroundWindow, GetWindowThreadProcessId};

    let mut owner = 0;
    // The foreground HWND belongs to winit, so SDL cannot test its focus.
    unsafe { GetWindowThreadProcessId(GetForegroundWindow(), Some(&mut owner)) };
    owner == std::process::id()
}

#[cfg(not(windows))]
fn focused() -> bool {
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use sdl3::joystick::{JoystickType, VirtualJoystickDescription};

    #[test]
    fn reads_virtual_gamepad_and_releases_inputs_on_disconnect() {
        let mut devices = Devices::new().unwrap();
        devices.poll(true);
        devices.pads.clear(); // Isolate the test from physical controllers already connected.
        devices.wheels.clear();
        devices.poll(true);

        let description = VirtualJoystickDescription::new()
            .name("CMR2 test controller")
            .joystick_type(JoystickType::Gamepad)
            .with_axes([
                Axis::LeftX,
                Axis::LeftY,
                Axis::RightX,
                Axis::RightY,
                Axis::TriggerLeft,
                Axis::TriggerRight,
            ])
            .with_buttons(BUTTONS);
        let connection = devices
            .joysticks
            .attach_virtual_joystick(description)
            .unwrap();
        let pad = devices.joysticks.open(connection.id()).unwrap();
        devices.poll(true);

        pad.set_virtual_axis(Axis::LeftX as u32, -24_000).unwrap();
        pad.set_virtual_axis(Axis::RightX as u32, 24_000).unwrap();
        pad.set_virtual_axis(Axis::RightY as u32, -18_000).unwrap();
        pad.set_virtual_axis(Axis::TriggerRight as u32, 0).unwrap();
        pad.set_virtual_axis(Axis::TriggerLeft as u32, i16::MIN)
            .unwrap();
        pad.set_virtual_button(Button::South as u32, true).unwrap();
        let input = devices.poll(true);
        assert!((0.68..0.70).contains(&input.steer));
        assert!(input.steering_assist);
        assert!((0.71..0.73).contains(&input.look.x));
        assert!((-0.55..-0.53).contains(&input.look.y));
        assert!((0.46..0.49).contains(&input.throttle), "{}", input.throttle);
        assert_eq!(input.brake, 0.0);
        assert!(input.navigate(Button::DPadLeft));
        assert!(input.pressed(Button::South));

        pad.set_virtual_axis(Axis::TriggerLeft as u32, i16::MAX)
            .unwrap();
        let input = devices.poll(true);
        assert_eq!(input.brake, 1.0);
        assert!((0.46..0.49).contains(&input.throttle));
        assert!(input.held(Button::South));
        assert!(!input.pressed(Button::South));
        assert!(!input.navigate(Button::DPadLeft));

        pad.set_virtual_axis(Axis::LeftX as u32, 4_000).unwrap();
        let neutral = devices.poll(true);
        assert_eq!(neutral.steer, 0.0);
        assert!(!neutral.steering_assist);
        // SDL packs the enabled virtual buttons in enum order.
        let right = BUTTONS
            .iter()
            .filter(|&&button| (button as u32) < Button::DPadRight as u32)
            .count() as u32;
        pad.set_virtual_button(right, true).unwrap();
        let digital = devices.poll(true);
        assert_eq!(digital.steer, -1.0);
        assert!(!digital.steering_assist);
        pad.set_virtual_button(right, false).unwrap();
        pad.set_virtual_axis(Axis::LeftX as u32, -8_192).unwrap();
        let analog_left = devices.poll(true);
        assert!((0.117..0.119).contains(&analog_left.steer));
        assert!(analog_left.steering_assist);
        pad.set_virtual_axis(Axis::LeftX as u32, 8_192).unwrap();
        assert!((-0.119..-0.117).contains(&devices.poll(true).steer));
        pad.set_virtual_axis(Axis::LeftX as u32, i16::MIN)
            .unwrap();
        assert_eq!(devices.poll(true).steer, 1.0);

        let background = devices.poll(false);
        assert_eq!(background.throttle, 0.0);
        assert_eq!(background.look, Vec2::ZERO);
        assert!(!devices.poll(true).pressed(Button::South));

        drop(connection);
        let input = devices.poll(true);
        assert!(devices.pads.is_empty());
        assert_eq!(input.steer, 0.0);
        assert!(!input.steering_assist);
        assert_eq!(input.look, Vec2::ZERO);
        assert_eq!(input.throttle, 0.0);
        assert!(!input.held(Button::South));

        let description = VirtualJoystickDescription::new()
            .name("CMR2 unmapped joystick")
            .with_axis(Axis::LeftX)
            .with_button(Button::South);
        let connection = devices
            .joysticks
            .attach_virtual_joystick(description)
            .unwrap();
        let pad = devices.joysticks.open(connection.id()).unwrap();
        assert!(!devices.gamepads.is_gamepad(connection.id()));
        devices
            .gamepads
            .add_mapping(&format!(
                "{},CMR2 custom mapping,leftx:a0,righttrigger:b0,",
                pad.guid()
            ))
            .unwrap();
        pad.set_virtual_axis(0, i16::MAX).unwrap();
        pad.set_virtual_button(0, true).unwrap();
        let input = devices.poll(true);
        assert_eq!(input.steer, -1.0);
        assert_eq!(input.throttle, 1.0);
    }

    #[test]
    fn computes_rumble_and_ffb_torque_within_bounds() {
        assert_eq!(compute_rumble(20.0, 0.8, 0.5, 10_000.0, 0.0), (0.0, 0.0));
        let (lo_tarmac, hi_tarmac) = compute_rumble(25.0, 0.05, 0.0, 0.0, 1.0);
        let (lo_gravel, hi_gravel) = compute_rumble(25.0, 0.85, 0.4, 0.0, 1.0);
        let (lo_hit, hi_hit) = compute_rumble(25.0, 0.1, 0.0, 14_000.0, 1.0);
        assert!(lo_gravel > lo_tarmac && hi_gravel > hi_tarmac);
        assert!(lo_hit > 0.8 && hi_hit > 0.5);
        assert!(lo_hit <= 1.0 && hi_hit <= 1.0);

        assert_eq!(compute_ffb_torque(5.0, 10.0, 0.0, 20.0, 0.0), 0.0);
        assert_eq!(compute_ffb_torque(0.0, 0.0, 10_000.0, 20.0, 1.0), 0.0);
        let left = compute_ffb_torque(8.0, 15.0, 0.0, 25.0, 0.8);
        let right = compute_ffb_torque(-8.0, -15.0, 0.0, 25.0, 0.8);
        assert!(left > 0.0 && left <= 1.0);
        assert!(right < 0.0 && right >= -1.0);
        assert!((left + right).abs() < 1e-4);
    }

    #[test]
    fn button_name_roundtrips_all_bindable_buttons() {
        for button in PAD_BIND_BUTTONS {
            let name = button_name(button);
            assert_eq!(button_from_name(name), Some(button));
        }
    }
}
