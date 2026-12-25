#[cfg(windows)]
use windows::{
    Win32::UI::WindowsAndMessaging::{MB_ICONERROR, MessageBoxW},
    core::HSTRING,
};

#[cfg(feature = "demo")]
pub(crate) const ERROR_TITLE: &str = "Colin McRae Rally 2.0 — Démo";
#[cfg(not(feature = "demo"))]
pub(crate) const ERROR_TITLE: &str = "Colin McRae Rally 2.0";

pub(crate) fn show_error(title: &str, message: &str) {
    eprintln!("{title} : {message}");
    #[cfg(windows)]
    {
        unsafe {
            MessageBoxW(
                None,
                &HSTRING::from(message),
                &HSTRING::from(title),
                MB_ICONERROR,
            );
        }
    }
}

pub(crate) fn report_error(message: &str) {
    show_error(ERROR_TITLE, message);
}

pub(crate) fn install_panic_hook() {
    std::panic::set_hook(Box::new(|panic| {
        report_error(&panic.to_string());
    }));
}
