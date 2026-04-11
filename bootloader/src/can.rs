use core::{ops::BitXor, u32};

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
const BOOTLOADER_SIZE: u32 = 40 * 1024;

const BOOTLOADER_TIMEOUT_MILLIS: u64 = 500;
const FLASH_MAX_SIMULTANEOUS_ENTRIES: usize = 10;

const BEGIN_FLASH_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(22) });
const ACK_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(23) });
const RECEIVE_WORD_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(24) });
const FINISH_FLASH_MSG_ID: Id = Id::Standard(unsafe { StandardId::new_unchecked(25) });

static ACK_BOOTLOADER_ENTER_RESPONSE: [u8; 1] = [7];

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

    let frame = Frame::new_data(ACK_MSG_ID, &ACK_BOOTLOADER_ENTER_RESPONSE).unwrap();
    embassy_futures::block_on(send_future_can!(can1, can2, &frame));

    #[cfg(feature = "defmt")]
    defmt::info!("Erasing Flash");
    flash
        .blocking_erase(BOOTLOADER_SIZE, FLASH_SIZE as u32)
        .unwrap();

    #[cfg(feature = "defmt")]
    defmt::info!("Can Flashing start");

    let mut cache = FlashReceptionCache::new();

    loop {
        let msg = embassy_futures::block_on(async {
            loop {
                let Ok(received) = receive_future_can!(can1, can2).await else {
                    continue;
                };

                if *received.frame.id() == FINISH_FLASH_MSG_ID {
                    break CanFlashingReceiveMsgResult::FlashFinished;
                }
                if *received.frame.id() == RECEIVE_WORD_MSG_ID {
                    let addr: u32 = bytemuck::pod_read_unaligned(&received.frame.data()[0..4]);
                    break CanFlashingReceiveMsgResult::Msg(
                        addr,
                        received.frame.data()[4..8].try_into().unwrap(),
                    );
                }
            }
        });

        match msg {
            CanFlashingReceiveMsgResult::FlashFinished => {
                #[cfg(feature = "defmt")]
                defmt::info!("FINISHED CAN FLASHING");
                return;
            }
            CanFlashingReceiveMsgResult::Msg(addr, data) => {
                cache.add_entry(addr, data, |addr, data| {
                    flash.blocking_write(addr, &data).unwrap();
                    embassy_futures::block_on(async {
                        let frame = Frame::new_data(ACK_MSG_ID, &addr.to_le_bytes()).unwrap();
                        send_future_can!(can1, can2, &frame).await;
                    });
                })
            }
        }
    }
}

enum CanFlashingReceiveMsgResult {
    Msg(u32, [u8; 4]),
    FlashFinished,
}

struct FlashReceptionCache {
    entries: [FlashReceptionCacheEntry; FLASH_MAX_SIMULTANEOUS_ENTRIES],
}

impl FlashReceptionCache {
    pub fn new() -> Self {
        Self {
            entries: [FlashReceptionCacheEntry::new_empty(); FLASH_MAX_SIMULTANEOUS_ENTRIES],
        }
    }

    pub fn add_entry(
        &mut self,
        addr: u32,
        data: [u8; 4],
        populate_flash: impl FnOnce(u32, [u8; 8]),
    ) {
        let aligned_addr = addr & (u32::MAX.bitxor(0b111));

        for entry in &mut self.entries {
            if entry.is_used() && entry.addr == aligned_addr {
                entry.populate(addr, data);
                if entry.is_full() {
                    populate_flash(entry.base_addr(), entry.data());
                    entry.empty();
                }
                return;
            }
        }

        for entry in &mut self.entries {
            if !entry.is_used() {
                entry.initial_populate(addr, data);
                return;
            }
        }
    }
}

#[derive(Clone, Copy)]
struct FlashReceptionCacheEntry {
    addr: u32,
    first: [u8; 4],
    second: [u8; 4],
    first_populated: bool,
    second_populated: bool,
}

impl FlashReceptionCacheEntry {
    pub fn new_empty() -> Self {
        Self {
            addr: u32::MAX,
            first: Default::default(),
            second: Default::default(),
            first_populated: false,
            second_populated: false,
        }
    }

    pub fn is_used(&self) -> bool {
        self.first_populated || self.second_populated
    }

    pub fn base_addr(&self) -> u32 {
        self.addr
    }

    pub fn initial_populate(&mut self, addr: u32, data: [u8; 4]) {
        let aligned_addr = addr & (u32::MAX.bitxor(0b111));
        self.addr = aligned_addr;
        self.populate(addr, data);
    }

    pub fn populate(&mut self, addr: u32, data: [u8; 4]) {
        let is_second_half = (addr & 0b100) != 0;
        if !is_second_half {
            self.first = data;
            self.first_populated = true;
        } else {
            self.second = data;
            self.second_populated = true;
        }
    }

    pub fn is_full(&self) -> bool {
        self.first_populated && self.second_populated
    }

    pub fn data(&self) -> [u8; 8] {
        let mut data = [0; 8];
        data[0..4].clone_from_slice(&self.first);
        data[4..8].clone_from_slice(&self.second);
        data
    }

    pub fn empty(&mut self) {
        self.addr = u32::MAX;
        self.first_populated = false;
        self.second_populated = false;
    }
}
