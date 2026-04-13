#![no_std]
#![no_main]

use core::panic::PanicInfo;
use embassy_stm32::Peripherals;

#[cfg(feature = "can")]
mod can;

#[cfg(feature = "defmt")]
use defmt_rtt as _;

unsafe extern "C" {
    static _app_vector_table: u32;
}

#[panic_handler]
#[allow(unused)]
fn panic(info: &PanicInfo) -> ! {
    #[cfg(feature = "defmt")]
    defmt::error!("BOOTLOADER PANIC: {}", info);
    // (hardfault)
    cortex_m::asm::udf()
}

#[cfg(not(feature = "hse"))]
fn init_hal() -> Peripherals {
    let peripherals = embassy_stm32::init(embassy_stm32::Config::default());
    peripherals
}

#[cfg(feature = "hse")]
fn init_hal() -> Peripherals {
    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(embassy_stm32::rcc::Hse {
        #[rustfmt::skip]
        freq: embassy_stm32::time::Hertz(25000000),
        mode: embassy_stm32::rcc::HseMode::Oscillator,
    });
    config.rcc.sys = embassy_stm32::rcc::Sysclk::HSE;
    let peripherals = embassy_stm32::init(config);
    peripherals
}

async fn bootloader(mut spawner: embassy_executor::Spawner) {
    let peripherals = init_hal();

    #[cfg(feature = "can")]
    can::can_flashing(peripherals, &mut spawner).await;

    let _ = peripherals;
}

#[embassy_executor::main]
async fn main(spawner: embassy_executor::Spawner) -> ! {
    bootloader(spawner).await;

    let Some(core_peri) = cortex_m::Peripherals::take() else {
        panic!();
    };

    #[cfg(feature = "defmt")]
    {
        let _ = core_peri;
        defmt::info!("Jumping to APP");
        defmt::flush();
        // On defmt mode we want to not jump to the app and only debug the bootloader
        loop {
            cortex_m::asm::wfi();
        }
    }
    #[allow(unreachable_code)]
    {
        cortex_m::interrupt::disable();

        let mut rcc = unsafe { embassy_stm32::peripherals::RCC::steal() };
        embassy_stm32::rcc::reinit(embassy_stm32::rcc::Config::default(), &mut rcc);
        embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::TIM1>();
        embassy_stm32::rcc::disable::<embassy_stm32::peripherals::TIM1>();

        // NVIC
        for i in 0..8 {
            unsafe {
                core_peri.NVIC.icer[i].write(0xFFFF_FFFF);
            }
            unsafe {
                core_peri.NVIC.icpr[i].write(0xFFFF_FFFF);
            }
        }
        // Barriers
        cortex_m::asm::dsb();
        cortex_m::asm::isb();

        // TODO: Do a bound check on isp and reset vector
        unsafe {
            core_peri
                .SCB
                .vtor
                .write(&_app_vector_table as *const _ as u32);
            cortex_m::asm::dsb();
            cortex_m::asm::isb();

            cortex_m::interrupt::enable();
            cortex_m::asm::bootload(&_app_vector_table);
        }
        panic!("App returned");
    }
}
