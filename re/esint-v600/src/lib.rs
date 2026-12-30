//! Clean-room, zero-external-dependency Rust reimplementation of the
//! Epson Perfection V600 (GT-X820) proprietary interpreter `libesintA1.so.2.0.1`.

pub mod c_api;
pub mod calibrate;
pub mod driver;
pub mod esci;
pub mod pipeline;
pub mod service;
pub mod tables;
pub mod timing;
pub mod usb;
