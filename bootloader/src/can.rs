use embassy_stm32::{
    bind_interrupts,
    can::{self, Frame, StandardId, enums::TryReadError},
    flash::Flash,
    pac::Interrupt::FLASH,
    peripherals,
};

bind_interrupts!(
    struct Irqs {
        CAN2_TX => can::TxInterruptHandler<peripherals::CAN2>;
        CAN2_RX0 => can::Rx0InterruptHandler<peripherals::CAN2>;
        CAN2_RX1 => can::Rx1InterruptHandler<peripherals::CAN2>;
        CAN2_SCE => can::SceInterruptHandler<peripherals::CAN2>;
        CAN1_TX => can::TxInterruptHandler<peripherals::CAN1>;
        CAN1_RX0 => can::Rx0InterruptHandler<peripherals::CAN1>;
        CAN1_RX1 => can::Rx1InterruptHandler<peripherals::CAN1>;
        CAN1_SCE => can::SceInterruptHandler<peripherals::CAN1>;
    }
);

pub fn can_flashing(peri: &mut embassy_stm32::Peripherals) {
    defmt::info!("ENTERING CAN FLASHING");

    let mut canuno = can::Can::new(
        peri.CAN1.reborrow(),
        peri.PA11.reborrow(),
        peri.PA12.reborrow(),
        Irqs,
    );

    canuno.modify_filters().slave_filters().enable_bank(
        14,
        can::Fifo::Fifo1,
        can::filter::Mask32::accept_all(),
    );

    let mut can = can::Can::new(
        peri.CAN2.reborrow(),
        peri.PB12.reborrow(),
        peri.PB13.reborrow(),
        Irqs,
    );

    defmt::info!("bank_count: {:?}", can.modify_filters().num_banks());
    //can.modify_filters().slave_filters()

    can.set_bitrate(1000000);

    embassy_futures::block_on(can.enable());

    let msr = embassy_stm32::pac::CAN2.msr().read();
    let esr = embassy_stm32::pac::CAN2.esr().read();
    defmt::info!("MSR: {:08x}, ESR: {:08x}", msr.0, esr.0);

    if esr.boff() {
        defmt::error!("Bus Off! Check physical wiring and termination.");
    }

    let mut flash = Flash::new_blocking(peri.FLASH.reborrow());
    flash.blocking_write(0x4000, &[0, 0, 0, 0]).unwrap();
    let mut buf = [0; 8];
    let e = flash.blocking_erase(0x4000, 0x8000);
    defmt::info!("{:?}", e);
    flash.blocking_read(0x4000, &mut buf).unwrap();
    defmt::info!("READ: {:?}", buf);
    flash.blocking_write(0x4000, &[0, 1, 2, 3]).unwrap();
    flash.blocking_read(0x4000, &mut buf).unwrap();
    defmt::info!("READ: {:?}", buf);

    defmt::info!("RDY");
    let frame = Frame::new_data(StandardId::new(0).unwrap(), &[1]).unwrap();
    can.try_write(&frame).unwrap();

    loop {
        match can.try_read() {
            Ok(read) => defmt::info!("RECV: {:?}", read.frame),
            Err(TryReadError::Empty) => (),
            Err(TryReadError::BusError(bus_err)) => defmt::info!("BUS ERROR: {:?}", bus_err),
        }
    }
}
