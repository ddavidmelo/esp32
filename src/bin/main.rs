#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use esp_hal::{
    rtc_cntl::{Rtc, sleep::TimerWakeupSource},
    timer::timg::TimerGroup,
    gpio::{Level, Output, OutputConfig}
};

use defmt::info;

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    rtt_target::rtt_init_defmt!();

    let config = esp_hal::Config::default();
    let peripherals = esp_hal::init(config);
    
    let mut rtc = Rtc::new(peripherals.LPWR);
    let wakeup_source = TimerWakeupSource::new(Duration::from_secs(60).into());

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt =
        esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    info!("App initialized!");

    // TODO: Spawn some tasks
    let _ = spawner;

    let mut led = Output::new(peripherals.GPIO15, Level::High, OutputConfig::default());

    for _ in 0..10 {
        led.toggle();
        Timer::after(Duration::from_millis(200)).await;
    }
    led.set_low();

    loop {
        info!("Going to sleep");
        Timer::after(Duration::from_secs(1)).await;
        rtc.sleep_deep( &[&wakeup_source]);
    }
}
