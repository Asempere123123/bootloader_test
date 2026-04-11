use embassy_stm32::{
    bind_interrupts,
    can::{self, Frame, Id, StandardId},
    flash::Flash,
    peripherals,
};
use embassy_time::{Duration, WithTimeout};

// Has to be templated to the correct hash
const BOARD_ID: u64 = 1010;

const BOOTLOADER_TIMEOUT_MILLIS: u64 = 500;

const BEGIN_FLASH_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(22) });
const ACK_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(23) });

static ACK_BOOTLOADER_ENTER_RESPONSE: [u8; 1] = [1];

bind_interrupts!(
    struct IrqsCan1 {
        CAN1_TX => can::TxInterruptHandler<peripherals::CAN1>;
        CAN1_RX0 => can::Rx0InterruptHandler<peripherals::CAN1>;
        CAN1_RX1 => can::Rx1InterruptHandler<peripherals::CAN1>;
        CAN1_SCE => can::SceInterruptHandler<peripherals::CAN1>;
    }
);

#[cfg(feature = "can2")]
bind_interrupts!(
    struct IrqsCan2 {
        CAN2_TX => can::TxInterruptHandler<peripherals::CAN2>;
        CAN2_RX0 => can::Rx0InterruptHandler<peripherals::CAN2>;
        CAN2_RX1 => can::Rx1InterruptHandler<peripherals::CAN2>;
        CAN2_SCE => can::SceInterruptHandler<peripherals::CAN2>;
    }
);

macro_rules! receive_future_can {
    ($can1:expr, $can2:expr) => {{
        #[cfg(not(feature = "can2"))]
        {
            $can1.read()
        }

        #[cfg(feature = "can2")]
        {
            $can2.read()
        }
    }};
}

macro_rules! send_future_can {
    ($can1:expr, $can2:expr, $msg:expr) => {{
        #[cfg(not(feature = "can2"))]
        {
            $can1.write($msg)
        }

        #[cfg(feature = "can2")]
        {
            $can2.write($msg)
        }
    }};
}

pub fn can_flashing(peri: &mut embassy_stm32::Peripherals) {
    #[cfg(feature = "defmt")]
    defmt::info!("ENTERING CAN FLASHING");

    let mut can1 = can::Can::new(
        peri.CAN1.reborrow(),
        peri.PA11.reborrow(),
        peri.PA12.reborrow(),
        IrqsCan1,
    );

    #[cfg(feature = "can2")]
    let mut can2 = can::Can::new(
        peri.CAN2.reborrow(),
        peri.PB12.reborrow(),
        peri.PB13.reborrow(),
        IrqsCan2,
    );

    #[cfg(not(feature = "can2"))]
    can1.modify_filters()
        .enable_bank(0, can::Fifo::Fifo0, can::filter::Mask32::accept_all());
    #[cfg(feature = "can2")]
    can1.modify_filters().slave_filters().enable_bank(
        14,
        can::Fifo::Fifo1,
        can::filter::Mask32::accept_all(),
    );

    #[cfg(not(feature = "can2"))]
    {
        can1.set_bitrate(1000000);
        embassy_futures::block_on(can1.enable());
    }
    #[cfg(feature = "can2")]
    {
        can2.set_bitrate(1000000);
        embassy_futures::block_on(can2.enable());
    }

    let mut flash = Flash::new_blocking(peri.FLASH.reborrow());

    #[cfg(feature = "defmt")]
    defmt::info!("Can Flashing ready to recv");

    if embassy_futures::block_on(
        async {
            loop {
                let Ok(received) = receive_future_can!(can1, can2).await else {
                    continue;
                };

                let received_message_u64: u64 = bytemuck::pod_read_unaligned(received.frame.data());
                if *received.frame.id() == BEGIN_FLASH_MSG_ID && received_message_u64 == BOARD_ID {
                    break;
                }
            }
        }
        .with_timeout(Duration::from_millis(BOOTLOADER_TIMEOUT_MILLIS)),
    )
    .is_err()
    {
        #[cfg(feature = "defmt")]
        defmt::info!("Can flashing timed out");
        return;
    }

    let frame = Frame::new_data(ACK_MSG_ID, &ACK_BOOTLOADER_ENTER_RESPONSE).unwrap();
    embassy_futures::block_on(send_future_can!(can1, can2, &frame));

    #[cfg(feature = "defmt")]
    defmt::info!("Can Flashing start");

    /*loop {
        match can.try_read() {
            Ok(read) => defmt::info!("RECV: {:?}", read.frame),
            Err(TryReadError::Empty) => (),
            Err(TryReadError::BusError(bus_err)) => defmt::info!("BUS ERROR: {:?}", bus_err),
        }
    }*/
}
