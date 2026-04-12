use arrayvec::ArrayVec;
use embassy_stm32::{
    bind_interrupts,
    can::{self, Frame, Id, StandardId},
    flash::{FLASH_SIZE, Flash},
    peripherals,
};
use embassy_time::{Duration, WithTimeout};

// Has to be templated
const BOARD_ID: u64 = 1010;
const CAN_BITRATE: u32 = 1000000;
const BOOTLOADER_SIZE: usize = 40 * 1024;

const BOOTLOADER_TIMEOUT_MILLIS: u64 = 500;
const FLASH_WRITE_SIZE: usize = 128;

const BEGIN_FLASH_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(22) });
const ACK_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(23) });
const RECEIVE_WORD_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(24) });
const REVERT_WORD_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(25) });
const FINISH_FLASH_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(26) });

// Has to be templated
bind_interrupts!(
    struct IrqsCan1 {
        CAN1_TX => can::TxInterruptHandler<peripherals::CAN1>;
        CAN1_RX0 => can::Rx0InterruptHandler<peripherals::CAN1>;
        CAN1_RX1 => can::Rx1InterruptHandler<peripherals::CAN1>;
        CAN1_SCE => can::SceInterruptHandler<peripherals::CAN1>;
    }
);

// Has to be templated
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

    // Has to be templated
    let mut can1 = can::Can::new(
        peri.CAN1.reborrow(),
        peri.PA11.reborrow(),
        peri.PA12.reborrow(),
        IrqsCan1,
    );

    // Has to be templated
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
        can1.set_bitrate(CAN_BITRATE);
        embassy_futures::block_on(can1.enable());
    }
    #[cfg(feature = "can2")]
    {
        can2.set_bitrate(CAN_BITRATE);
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

                if *received.frame.id() == BEGIN_FLASH_MSG_ID
                    && bytemuck::pod_read_unaligned::<u64>(received.frame.data()) == BOARD_ID
                {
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

    let frame = Frame::new_data(ACK_MSG_ID, &[]).unwrap();
    embassy_futures::block_on(send_future_can!(can1, can2, &frame));

    #[cfg(feature = "defmt")]
    defmt::info!("Erasing Flash");
    flash
        .blocking_erase(BOOTLOADER_SIZE as u32, FLASH_SIZE as u32)
        .unwrap();

    #[cfg(feature = "defmt")]
    defmt::info!("Can Flashing start");

    let mut flasher = Flasher::new();

    embassy_futures::block_on(async {
        loop {
            let Ok(received) = receive_future_can!(can1, can2).await else {
                continue;
            };

            if *received.frame.id() == FINISH_FLASH_MSG_ID {
                break;
            }
            if *received.frame.id() == RECEIVE_WORD_MSG_ID {
                flasher.register_entry(
                    received.frame.data(),
                    || {
                        embassy_futures::block_on(async {
                            let frame = Frame::new_data(ACK_MSG_ID, &[]).unwrap();
                            send_future_can!(can1, can2, &frame).await;
                        })
                    },
                    |offset, data| flash.blocking_write(offset as u32, data).unwrap(),
                );
            }
            if *received.frame.id() == REVERT_WORD_MSG_ID {
                flasher.reset(|| {
                    embassy_futures::block_on(async {
                        let frame = Frame::new_data(ACK_MSG_ID, &[]).unwrap();
                        send_future_can!(can1, can2, &frame).await;
                    })
                });
                continue;
            }
        }
    });

    #[cfg(feature = "defmt")]
    defmt::info!("FINISHED CAN FLASHING");
}

struct Flasher {
    cache: ArrayVec<u8, FLASH_WRITE_SIZE>,
    memory_offset: usize,
}

impl Flasher {
    pub fn new() -> Self {
        Self {
            cache: ArrayVec::new(),
            memory_offset: 0,
        }
    }

    pub fn register_entry(
        &mut self,
        val: &[u8],
        send_ack: impl FnOnce(),
        write_flash: impl FnOnce(usize, &[u8]),
    ) {
        self.cache.extend(val.iter().copied());

        if self.cache.is_full() {
            send_ack();
            write_flash(self.memory_offset + BOOTLOADER_SIZE, self.cache.as_slice());
            self.memory_offset += FLASH_WRITE_SIZE;
            self.cache.clear();
        }
    }

    pub fn reset(&mut self, send_ack: impl FnOnce()) {
        self.cache.clear();
        send_ack();
    }
}
