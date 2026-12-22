//! Сигнали рукавів пневмомагістралей. Порт pneumo-hose-data.h.

// ---- Вихідні сигнали рукава ----
/// Керування: 1.0 — з'єднати, −1.0 — роз'єднати, 0.0 — лишити
pub const HOSE_OUTPUT_REF_STATE: usize = 0;
pub const HOSE_OUTPUT_PIPE_PRESSURE: usize = 1;
pub const HOSE_OUTPUT_FLOW_COEFF: usize = 2;
/// Довжина середньої частини рукава, м
pub const HOSE_OUTPUT_LENGTH_MIDDLE: usize = 3;
/// Довжина жорсткого закінчення з головкою, м
pub const HOSE_OUTPUT_LENGTH_HEAD: usize = 4;
pub const HOSE_OUTPUT_ROOT_COORD_X: usize = 5;
pub const HOSE_OUTPUT_ROOT_COORD_Y: usize = 6;
pub const HOSE_OUTPUT_ROOT_COORD_Z: usize = 7;
pub const HOSE_SIZE_OF_OUTPUTS: usize = 8;

// ---- Вхідні сигнали рукава ----
/// 1.0 — повернути до з'єднання, 0.0 — лишити вільним
pub const HOSE_INPUT_REF_CONNECTED: usize = 0;
pub const HOSE_INPUT_IS_CONNECTED: usize = 1;
pub const HOSE_INPUT_FLOW_TO_PIPE: usize = 2;
pub const HOSE_INPUT_HEAD_ROOT_COORD_X: usize = 3;
pub const HOSE_INPUT_HEAD_ROOT_COORD_Y: usize = 4;
pub const HOSE_INPUT_HEAD_ROOT_COORD_Z: usize = 5;
/// Кут вигину вгору перед головкою, рад
pub const HOSE_INPUT_HEAD_ROOT_ANGLE_UP: usize = 6;
pub const HOSE_SIZE_OF_INPUTS: usize = 7;

// ---- Лінії ЕПТ (за межами базових сигналів) ----
/// Кількість ліній керування ЕПТ (вихід)
pub const HOSE_OUTPUT_EPB_LINES_NUM: usize = HOSE_SIZE_OF_OUTPUTS;
/// Індекс початку масиву сигналів ліній ЕПТ
pub const BEGIN_OF_EPB_LINE_SIGNALS: usize = HOSE_OUTPUT_EPB_LINES_NUM + 1;
pub const EPB_LINE_VOLTAGE: usize = 0;
pub const EPB_LINE_FREQUENCY: usize = 1;
pub const EPB_LINE_CURRENT: usize = 2;
pub const SIZE_OF_SIGNALS_PER_EPB_LINE: usize = 3;
/// Кількість з'єднаних ліній ЕПТ (вхід)
pub const HOSE_INPUT_EPB_CONNECTED_NUM: usize = HOSE_OUTPUT_EPB_LINES_NUM;
