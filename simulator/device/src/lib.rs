//! Порт бібліотеки simulator/device RRS: базовий `Device`, з'єднання
//! (`Joint`) та пристрої загального призначення.

pub mod device;
pub mod device_joint;
pub mod device_registry;
pub mod coupling;
pub mod coupling_data;
pub mod coupling_operating_rod;
pub mod pneumo_hose;
pub mod pneumo_hose_data;
pub mod signals;
pub mod timer;
pub mod trigger;
pub mod trigger_control;

pub mod airdistributor;
pub mod battery;
pub mod electro_airdistributor;
pub mod pantograph;
pub mod pneumo_anglecock;

pub mod brake_auto_mode;
pub mod brake_mech;
pub mod brake_shoes;
pub mod brake_crane;
pub mod brake_device;
pub mod loco_crane;
pub mod reservoir;
pub mod registrator;

pub mod epb_2line_control;
pub mod epb_converter;

pub use device::{ConfigDirs, ConfigReader, Device, DeviceBase, StateVector, ZERO};
pub use device_joint::{Joint, JointBase};
pub use registrator::Registrator;
pub use device_registry::{DeviceId, DeviceRegistry};
