//! Реєстр пристроїв поїзда з ідентифікаторами.
//!
//! У RRS пристрої належать вагонам, а з'єднання (Joint) тримають на них
//! сирі вказівники `Device*`. Тут пристрої лежать у реєстрі, а всі, кому
//! потрібен доступ (з'єднання, згодом Train/Vehicle), тримають `DeviceId`.
//!
//! `DeviceId` — індекс + покоління: ID видаленого пристрою не "оживає",
//! навіть якщо його слот зайняв новий пристрій.

use std::any::Any;

use crate::device::Device;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DeviceId {
    index: u32,
    generation: u32,
}

struct Slot {
    generation: u32,
    device: Option<Box<dyn Device>>,
}

#[derive(Default)]
pub struct DeviceRegistry {
    slots: Vec<Slot>,
    free: Vec<u32>,
}

impl DeviceRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    /// Додати пристрій, отримати його ID
    pub fn insert(&mut self, device: Box<dyn Device>) -> DeviceId {
        if let Some(index) = self.free.pop() {
            let slot = &mut self.slots[index as usize];
            slot.device = Some(device);
            DeviceId { index, generation: slot.generation }
        } else {
            let index = u32::try_from(self.slots.len()).expect("забагато пристроїв");
            self.slots.push(Slot { generation: 0, device: Some(device) });
            DeviceId { index, generation: 0 }
        }
    }

    /// Вилучити пристрій. Усі старі ID на нього стають недійсними.
    pub fn remove(&mut self, id: DeviceId) -> Option<Box<dyn Device>> {
        let slot = self.slot_mut(id)?;
        let device = slot.device.take();
        slot.generation = slot.generation.wrapping_add(1);
        self.free.push(id.index);
        device
    }

    pub fn contains(&self, id: DeviceId) -> bool {
        self.get(id).is_some()
    }

    pub fn get(&self, id: DeviceId) -> Option<&dyn Device> {
        let slot = self.slots.get(id.index as usize)?;
        if slot.generation != id.generation {
            return None;
        }
        slot.device.as_deref()
    }

    pub fn get_mut(&mut self, id: DeviceId) -> Option<&mut (dyn Device + 'static)> {
        self.slot_mut(id)?.device.as_deref_mut()
    }

    /// Типізований доступ: `None`, якщо ID недійсний або пристрій іншого типу.
    /// Потрібен, коли власник пристрою (вагон) викликає його власні методи,
    /// а у реєстрі пристрій лежить як `dyn Device` для з'єднань.
    pub fn get_as<T: Device>(&self, id: DeviceId) -> Option<&T> {
        let dev: &dyn Device = self.get(id)?;
        (dev as &dyn Any).downcast_ref::<T>()
    }

    pub fn get_as_mut<T: Device>(&mut self, id: DeviceId) -> Option<&mut T> {
        let dev: &mut dyn Device = self.get_mut(id)?;
        (dev as &mut dyn Any).downcast_mut::<T>()
    }

    /// Два різні пристрої одночасно на запис (як FWD і BWD у з'єднанні).
    /// `None`, якщо хоч один ID недійсний або це той самий пристрій.
    pub fn get2_mut(
        &mut self,
        a: DeviceId,
        b: DeviceId,
    ) -> Option<(&mut (dyn Device + 'static), &mut (dyn Device + 'static))> {
        if a.index == b.index || !self.contains(a) || !self.contains(b) {
            return None;
        }
        let (lo, hi, swapped) = if a.index < b.index { (a, b, false) } else { (b, a, true) };
        let (left, right) = self.slots.split_at_mut(hi.index as usize);
        let lo_dev = left[lo.index as usize].device.as_deref_mut()?;
        let hi_dev = right[0].device.as_deref_mut()?;
        Some(if swapped { (hi_dev, lo_dev) } else { (lo_dev, hi_dev) })
    }

    pub fn len(&self) -> usize {
        self.slots.len() - self.free.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    fn slot_mut(&mut self, id: DeviceId) -> Option<&mut Slot> {
        let slot = self.slots.get_mut(id.index as usize)?;
        (slot.generation == id.generation && slot.device.is_some()).then_some(slot)
    }
}