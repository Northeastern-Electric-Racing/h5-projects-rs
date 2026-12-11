//! Brings up Ethernet and publishes over MQTT. Queue a value with
//! `ethernet::try_publish(topic, values)`. It never blocks and returns false if
//! the queue is full.

use core::str::Bytes;

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::{Peri, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use nereth::{NerEth, topics, IntoNerMessage};

use crate::const_str_eq;
use crate::{faults, faults::Fault};

const ID: u8 = 4;

pub struct EthernetResources {
    pub phy_reset: Peri<'static, peripherals::PE10>,
    pub rng: Peri<'static, peripherals::RNG>,
    pub eth: Peri<'static, peripherals::ETH>,
    pub ref_clk: Peri<'static, peripherals::PA1>,
    pub crs: Peri<'static, peripherals::PA7>,
    pub rx_d0: Peri<'static, peripherals::PC4>,
    pub rx_d1: Peri<'static, peripherals::PC5>,
    pub tx_d0: Peri<'static, peripherals::PB12>,
    pub tx_d1: Peri<'static, peripherals::PB15>,
    pub tx_en: Peri<'static, peripherals::PA5>,
    pub sma: Peri<'static, peripherals::ETH_SMA>,
    pub mdio: Peri<'static, peripherals::PA2>,
    pub mdc: Peri<'static, peripherals::PC1>,
}

topics! {
    Acceleration => "VCU_Ethernet/A/Acceleration", "mg";
    Gyro         => "VCU_Ethernet/A/Gyro",         "mdps";
    GitHash      => "NER/LiteratalData/GitInfo/VCU/Git_Hash",       "";
    GitDirty      => "NER/LiteratalData/GitInfo/VCU/Git_Dirty",     "";
}

pub static OUTGOING: Channel<CriticalSectionRawMutex, Packet, 8> = Channel::new();

pub fn try_publish(topic: Topic, values: Values) -> bool {
    OUTGOING.try_send(Packet { topic, values }).is_ok()
}

#[embassy_executor::task]
pub async fn ethernet_task(spawner: Spawner, r: EthernetResources) {
    let mut phy_reset = Output::new(r.phy_reset, Level::Low, Speed::Low);
    phy_reset.set_low();
    Timer::after_millis(500).await;
    phy_reset.set_high();

    let eth = match NerEth::<ID>::new(
        spawner, r.rng, r.eth, r.ref_clk, r.crs, r.rx_d0, r.rx_d1, r.tx_d0, r.tx_d1, r.tx_en,
        r.sma, r.mdio, r.mdc,
    )
    .await
    {
        Ok(eth) => eth,
        Err(e) => {
            defmt::error!("Failed to initialize ethernet: {:?}", e);
            faults::trigger_fault(Fault::ETHERNET_FAULT);
            return;
        }
    };

    let Some(mut publishers) = Topic::publishers(&eth).await else {
        defmt::error!("Failed to get publishers");
        faults::trigger_fault(Fault::ETHERNET_FAULT);
        return;
    };

    loop {
        let packet = OUTGOING.receive().await;
        let p = &mut publishers[packet.topic as usize];
        match packet.values {
            Values::Floats(v) => p.send_values(v).await,
            Values::Str(s)  => p.send_values(s).await,
            Values::Bytes(b) => p.send_values(b).await,
        };
    };

}
