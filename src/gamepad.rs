use macroquad::math::{Vec2, vec2};
use sdl3::{
    EventPump, GamepadSubsystem, JoystickSubsystem, Sdl,
    event::Event,
    gamepad::{Axis, Gamepad},
    joystick::JoystickId,
};

pub use sdl3::gamepad::Button;

const MENU_AXES: [(Button, Axis, i16); 4] = [
    (Button::DPadLeft, Axis::LeftX, -1),
    (Button::DPadRight, Axis::LeftX, 1),
    (Button::DPadUp, Axis::LeftY, -1),
    (Button::DPadDown, Axis::LeftY, 1),
];
const BUTTONS: [Button; 13] = [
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
}

impl PadInput {
    pub fn held(&self, button: Button) -> bool {
        self.buttons & bit(button) != 0
    }

    pub fn pressed(&self, button: Button) -> bool {
        self.pressed & bit(button) != 0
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
        self.steering_assist |= pad.has_axis(Axis::LeftX);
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
pub struct Gamepads(Option<Devices>);

impl Gamepads {
    pub fn new() -> Self {
        match Devices::new() {
            Ok(devices) => Self(Some(devices)),
            Err(error) => {
                eprintln!("Manettes indisponibles : {error}");
                Self::default()
            }
        }
    }

    pub fn poll(&mut self) -> PadInput {
        self.0
            .as_mut()
            .map_or_else(PadInput::default, |devices| devices.poll(focused()))
    }
}

struct Devices {
    pads: Vec<(JoystickId, Gamepad)>,
    events: EventPump,
    gamepads: GamepadSubsystem,
    joysticks: JoystickSubsystem,
    _sdl: Sdl,
    held: u32,
    directions: u32,
    focused: bool,
}

impl Devices {
    fn new() -> Result<Self, sdl3::Error> {
        let sdl = sdl3::init()?;
        // SDL only handles controllers. Macroquad retains ownership of the window.
        let mut devices = Self {
            pads: Vec::new(),
            events: sdl.event_pump()?,
            gamepads: sdl.gamepad()?,
            joysticks: sdl.joystick()?,
            _sdl: sdl,
            held: 0,
            directions: 0,
            focused: false,
        };
        for id in devices.gamepads.gamepads()? {
            devices.add(id);
        }
        Ok(devices)
    }

    fn add(&mut self, id: JoystickId) {
        if !self.gamepads.is_gamepad(id) {
            if let Ok(raw) = self.joysticks.open(id) {
                eprintln!(
                    "Périphérique sans mapping SDL : {} ({})",
                    raw.name(),
                    raw.guid()
                );
            }
        } else if !self.pads.iter().any(|(open, _)| *open == id) {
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

    fn poll(&mut self, focused: bool) -> PadInput {
        while let Some(event) = self.events.poll_event() {
            match event {
                Event::JoyDeviceAdded { which, .. } if !self.gamepads.is_gamepad(which) => {
                    self.add(which);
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
        input.steering_assist &= !input.digital_steering;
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
        if focused { input } else { PadInput::default() }
    }
}

#[cfg(windows)]
fn focused() -> bool {
    use windows::Win32::UI::WindowsAndMessaging::{GetForegroundWindow, GetWindowThreadProcessId};

    let mut owner = 0;
    // The foreground HWND belongs to Macroquad, so SDL cannot test its focus.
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
        assert!(neutral.steering_assist);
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
        assert!((0.117..0.119).contains(&devices.poll(true).steer));
        pad.set_virtual_axis(Axis::LeftX as u32, 8_192).unwrap();
        assert!((-0.119..-0.117).contains(&devices.poll(true).steer));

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
}
