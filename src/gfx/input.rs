use std::collections::{HashSet, VecDeque};

use winit::event::{ElementState, MouseButton as WinitMouseButton};
use winit::keyboard::KeyCode as WinitKey;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum KeyCode {
    A,
    B,
    C,
    D,
    E,
    F,
    G,
    H,
    I,
    J,
    K,
    L,
    M,
    N,
    O,
    P,
    Q,
    R,
    S,
    T,
    U,
    V,
    W,
    X,
    Y,
    Z,
    Left,
    Right,
    Up,
    Down,
    Space,
    Escape,
    Enter,
    KpEnter,
    Backspace,
    LeftShift,
    RightShift,
    LeftControl,
    RightControl,
    F1,
    F2,
    F3,
    F4,
    F5,
    F6,
    F7,
    F8,
    F9,
    F10,
    F11,
    F12,
    Home,
    Key0,
    Key1,
    Key2,
    Key3,
    Key4,
    Key5,
    Key6,
    Key7,
    Key8,
    Key9,
    Tab,
    Insert,
    Delete,
    End,
    PageUp,
    PageDown,
    LeftAlt,
    RightAlt,
    Minus,
    Equal,
    LeftBracket,
    RightBracket,
    Semicolon,
    Apostrophe,
    Comma,
    Period,
    Slash,
    Backslash,
    GraveAccent,
    Kp0,
    Kp1,
    Kp2,
    Kp3,
    Kp4,
    Kp5,
    Kp6,
    Kp7,
    Kp8,
    Kp9,
    KpAdd,
    KpSubtract,
    KpMultiply,
    KpDivide,
    KpDecimal,
}

impl KeyCode {
    pub(crate) fn from_winit(code: WinitKey) -> Option<Self> {
        Some(match code {
            WinitKey::KeyA => Self::A,
            WinitKey::KeyB => Self::B,
            WinitKey::KeyC => Self::C,
            WinitKey::KeyD => Self::D,
            WinitKey::KeyE => Self::E,
            WinitKey::KeyF => Self::F,
            WinitKey::KeyG => Self::G,
            WinitKey::KeyH => Self::H,
            WinitKey::KeyI => Self::I,
            WinitKey::KeyJ => Self::J,
            WinitKey::KeyK => Self::K,
            WinitKey::KeyL => Self::L,
            WinitKey::KeyM => Self::M,
            WinitKey::KeyN => Self::N,
            WinitKey::KeyO => Self::O,
            WinitKey::KeyP => Self::P,
            WinitKey::KeyQ => Self::Q,
            WinitKey::KeyR => Self::R,
            WinitKey::KeyS => Self::S,
            WinitKey::KeyT => Self::T,
            WinitKey::KeyU => Self::U,
            WinitKey::KeyV => Self::V,
            WinitKey::KeyW => Self::W,
            WinitKey::KeyX => Self::X,
            WinitKey::KeyY => Self::Y,
            WinitKey::KeyZ => Self::Z,
            WinitKey::ArrowLeft => Self::Left,
            WinitKey::ArrowRight => Self::Right,
            WinitKey::ArrowUp => Self::Up,
            WinitKey::ArrowDown => Self::Down,
            WinitKey::Space => Self::Space,
            WinitKey::Escape => Self::Escape,
            WinitKey::Enter => Self::Enter,
            WinitKey::NumpadEnter => Self::KpEnter,
            WinitKey::Backspace => Self::Backspace,
            WinitKey::ShiftLeft => Self::LeftShift,
            WinitKey::ShiftRight => Self::RightShift,
            WinitKey::ControlLeft => Self::LeftControl,
            WinitKey::ControlRight => Self::RightControl,
            WinitKey::F1 => Self::F1,
            WinitKey::F2 => Self::F2,
            WinitKey::F3 => Self::F3,
            WinitKey::F4 => Self::F4,
            WinitKey::F5 => Self::F5,
            WinitKey::F6 => Self::F6,
            WinitKey::F7 => Self::F7,
            WinitKey::F8 => Self::F8,
            WinitKey::F9 => Self::F9,
            WinitKey::F10 => Self::F10,
            WinitKey::F11 => Self::F11,
            WinitKey::F12 => Self::F12,
            WinitKey::Home => Self::Home,
            WinitKey::Digit0 => Self::Key0,
            WinitKey::Digit1 => Self::Key1,
            WinitKey::Digit2 => Self::Key2,
            WinitKey::Digit3 => Self::Key3,
            WinitKey::Digit4 => Self::Key4,
            WinitKey::Digit5 => Self::Key5,
            WinitKey::Digit6 => Self::Key6,
            WinitKey::Digit7 => Self::Key7,
            WinitKey::Digit8 => Self::Key8,
            WinitKey::Digit9 => Self::Key9,
            WinitKey::Tab => Self::Tab,
            WinitKey::Insert => Self::Insert,
            WinitKey::Delete => Self::Delete,
            WinitKey::End => Self::End,
            WinitKey::PageUp => Self::PageUp,
            WinitKey::PageDown => Self::PageDown,
            WinitKey::AltLeft => Self::LeftAlt,
            WinitKey::AltRight => Self::RightAlt,
            WinitKey::Minus => Self::Minus,
            WinitKey::Equal => Self::Equal,
            WinitKey::BracketLeft => Self::LeftBracket,
            WinitKey::BracketRight => Self::RightBracket,
            WinitKey::Semicolon => Self::Semicolon,
            WinitKey::Quote => Self::Apostrophe,
            WinitKey::Comma => Self::Comma,
            WinitKey::Period => Self::Period,
            WinitKey::Slash => Self::Slash,
            WinitKey::Backslash => Self::Backslash,
            WinitKey::Backquote => Self::GraveAccent,
            WinitKey::Numpad0 => Self::Kp0,
            WinitKey::Numpad1 => Self::Kp1,
            WinitKey::Numpad2 => Self::Kp2,
            WinitKey::Numpad3 => Self::Kp3,
            WinitKey::Numpad4 => Self::Kp4,
            WinitKey::Numpad5 => Self::Kp5,
            WinitKey::Numpad6 => Self::Kp6,
            WinitKey::Numpad7 => Self::Kp7,
            WinitKey::Numpad8 => Self::Kp8,
            WinitKey::Numpad9 => Self::Kp9,
            WinitKey::NumpadAdd => Self::KpAdd,
            WinitKey::NumpadSubtract => Self::KpSubtract,
            WinitKey::NumpadMultiply => Self::KpMultiply,
            WinitKey::NumpadDivide => Self::KpDivide,
            WinitKey::NumpadDecimal => Self::KpDecimal,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MouseButton {
    Left,
    Right,
    Middle,
}

impl MouseButton {
    pub(crate) fn from_winit(button: WinitMouseButton) -> Option<Self> {
        Some(match button {
            WinitMouseButton::Left => Self::Left,
            WinitMouseButton::Right => Self::Right,
            WinitMouseButton::Middle => Self::Middle,
            _ => return None,
        })
    }
}

#[derive(Default)]
pub(crate) struct InputState {
    pub keys_down: HashSet<KeyCode>,
    pub keys_pressed: HashSet<KeyCode>,
    pub last_key_pressed: Option<KeyCode>,
    pub mouse_down: HashSet<MouseButton>,
    pub mouse_pressed: HashSet<MouseButton>,
    pub mouse_pos: (f32, f32),
    pub mouse_wheel: (f32, f32),
    pub chars_pressed: VecDeque<char>,
}

impl InputState {
    pub fn on_key(&mut self, key: KeyCode, state: ElementState, repeat: bool) {
        match state {
            ElementState::Pressed => {
                self.keys_down.insert(key);
                if !repeat {
                    self.keys_pressed.insert(key);
                    self.last_key_pressed = Some(key);
                }
            }
            ElementState::Released => {
                self.keys_down.remove(&key);
            }
        }
    }

    pub fn on_text(&mut self, text: &str) {
        for ch in text.chars() {
            if !ch.is_control() {
                self.chars_pressed.push_back(ch);
            }
        }
    }

    pub fn on_mouse_button(&mut self, button: MouseButton, state: ElementState) {
        match state {
            ElementState::Pressed => {
                if self.mouse_down.insert(button) {
                    self.mouse_pressed.insert(button);
                }
            }
            ElementState::Released => {
                self.mouse_down.remove(&button);
            }
        }
    }

    pub fn on_cursor_moved(&mut self, x: f32, y: f32) {
        self.mouse_pos = (x, y);
    }

    pub fn on_mouse_wheel(&mut self, dx: f32, dy: f32) {
        self.mouse_wheel.0 += dx;
        self.mouse_wheel.1 += dy;
    }

    pub fn clear_on_focus_loss(&mut self) {
        self.keys_down.clear();
        self.mouse_down.clear();
    }

    pub fn end_frame(&mut self) {
        self.keys_pressed.clear();
        self.last_key_pressed = None;
        self.mouse_pressed.clear();
        self.mouse_wheel = (0.0, 0.0);
        self.chars_pressed.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_extended_keycodes_and_accumulates_mouse_wheel() {
        assert_eq!(KeyCode::from_winit(WinitKey::F4), Some(KeyCode::F4));
        assert_eq!(KeyCode::from_winit(WinitKey::Digit7), Some(KeyCode::Key7));
        assert_eq!(
            KeyCode::from_winit(WinitKey::BracketLeft),
            Some(KeyCode::LeftBracket)
        );
        assert_eq!(KeyCode::from_winit(WinitKey::Tab), Some(KeyCode::Tab));
        assert_eq!(KeyCode::from_winit(WinitKey::NumpadAdd), Some(KeyCode::KpAdd));

        let mut input = InputState::default();
        input.on_mouse_wheel(0.5, 1.0);
        input.on_mouse_wheel(-0.25, 2.0);
        assert_eq!(input.mouse_wheel, (0.25, 3.0));
        input.end_frame();
        assert_eq!(input.mouse_wheel, (0.0, 0.0));
    }
}
