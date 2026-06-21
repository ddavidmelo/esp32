use anyhow::Result;
use esp_idf_hal::delay::FreeRtos;
use esp_idf_hal::ledc::{
    LedcDriver, LedcTimerDriver,
    config::{TimerConfig, Resolution},
};
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_svc::hal::gpio::{Output, PinDriver};
use esp_idf_hal::units::Hertz;

fn main() -> Result<()> {
    esp_idf_sys::link_patches();

    let peripherals = Peripherals::take().unwrap();

    // let pin = peripherals.pins.gpio2;
    let pin = peripherals.pins.gpio2;


    let mut mosfet_en = PinDriver::output(peripherals.pins.gpio1)?;
    mosfet_en.set_high()?;

    // ✅ 50 Hz + higher resolution (required for servos on ESP32-C6)
    let timer = LedcTimerDriver::new(
        peripherals.ledc.timer0,
        &TimerConfig::default()
            .frequency(Hertz(50))
            .resolution(Resolution::Bits14),
    )?;

    let mut channel = LedcDriver::new(
        peripherals.ledc.channel0,
        &timer,
        pin,
    )?;

    let max_duty = channel.get_max_duty();

    let stop = 1500;
    let cw = 1900;
    let ccw = 1300;

    let clockwise = false;

    loop {
        let pulse = if clockwise { cw } else { ccw };

        channel.set_duty((pulse * max_duty) / 20_000)?;
        FreeRtos::delay_ms(10000);

        channel.set_duty(0)?;
        FreeRtos::delay_ms(2000);
    }
}