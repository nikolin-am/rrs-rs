// Згенеровано з common-headers/key-symbols.h (RRS). Не редагувати вручну.

// ---- KeySymbol ----
pub const KEY_UNDEFINED: u16 = 0x0;
/// Пробел
pub const KEY_SPACE: u16 = 0x20;
pub const KEY_0: u16 = b'0' as u16;
pub const KEY_1: u16 = b'1' as u16;
pub const KEY_2: u16 = b'2' as u16;
pub const KEY_3: u16 = b'3' as u16;
pub const KEY_4: u16 = b'4' as u16;
pub const KEY_5: u16 = b'5' as u16;
pub const KEY_6: u16 = b'6' as u16;
pub const KEY_7: u16 = b'7' as u16;
pub const KEY_8: u16 = b'8' as u16;
pub const KEY_9: u16 = b'9' as u16;
/// | ф |
pub const KEY_A: u16 = b'a' as u16;
/// | и |
pub const KEY_B: u16 = b'b' as u16;
/// | с |
pub const KEY_C: u16 = b'c' as u16;
/// | в |
pub const KEY_D: u16 = b'd' as u16;
/// | у |
pub const KEY_E: u16 = b'e' as u16;
/// | а |
pub const KEY_F: u16 = b'f' as u16;
/// | п |
pub const KEY_G: u16 = b'g' as u16;
/// | р |
pub const KEY_H: u16 = b'h' as u16;
/// | ш |
pub const KEY_I: u16 = b'i' as u16;
/// | о |
pub const KEY_J: u16 = b'j' as u16;
/// | л |
pub const KEY_K: u16 = b'k' as u16;
/// | д |
pub const KEY_L: u16 = b'l' as u16;
/// | ь |
pub const KEY_M: u16 = b'm' as u16;
/// | т |
pub const KEY_N: u16 = b'n' as u16;
/// | щ |
pub const KEY_O: u16 = b'o' as u16;
/// | з |
pub const KEY_P: u16 = b'p' as u16;
/// | й |
pub const KEY_Q: u16 = b'q' as u16;
/// | к |
pub const KEY_R: u16 = b'r' as u16;
/// | ы |
pub const KEY_S: u16 = b's' as u16;
/// | е |
pub const KEY_T: u16 = b't' as u16;
/// | г |
pub const KEY_U: u16 = b'u' as u16;
/// | м |
pub const KEY_V: u16 = b'v' as u16;
/// | ц |
pub const KEY_W: u16 = b'w' as u16;
/// | ч |
pub const KEY_X: u16 = b'x' as u16;
/// | н |
pub const KEY_Y: u16 = b'y' as u16;
/// | я |
pub const KEY_Z: u16 = b'z' as u16;
/// | ' | э |
pub const KEY_QUOTE: u16 = 0x27;
/// | , | б |
pub const KEY_COMMA: u16 = 0x2C;
/// | - |
pub const KEY_MINUS: u16 = 0x2D;
/// | . | ю |
pub const KEY_PERIOD: u16 = 0x2E;
/// | / | . |
pub const KEY_SLASH: u16 = 0x2F;
/// | ; | ж |
pub const KEY_SEMICOLON: u16 = 0x3B;
/// | = |
pub const KEY_EQUALS: u16 = 0x3D;
/// | [ | х |
pub const KEY_LEFTBRACKET: u16 = 0x5B;
/// | \ |
pub const KEY_BACKSLASH: u16 = 0x5C;
/// | ] | ъ |
pub const KEY_RIGHTBRACKET: u16 = 0x5D;
/// | ~ | ё |
pub const KEY_TILDE: u16 = 0x7E;
/// BackSpace
pub const KEY_BACKSPACE: u16 = 0xFF08;
/// Tab
pub const KEY_TAB: u16 = 0xFF09;
/// Return, Enter
pub const KEY_RETURN: u16 = 0xFF0D;
/// Scroll Lock
pub const KEY_SCROLL_LOCK: u16 = 0xFF14;
/// Escape
pub const KEY_ESCAPE: u16 = 0xFF1B;
/// PrintScreen
pub const KEY_PRINT: u16 = 0xFF61;
/// Home         / also Numpad 7 if Num Lock off
pub const KEY_HOME: u16 = 0xFF50;
/// Left arrow   / also Numpad 4 if Num Lock off
pub const KEY_LEFT: u16 = 0xFF51;
/// Up arrow     / also Numpad 8 if Num Lock off
pub const KEY_UP: u16 = 0xFF52;
/// Right arrow  / also Numpad 6 if Num Lock off
pub const KEY_RIGHT: u16 = 0xFF53;
/// Down arrow   / also Numpad 2 if Num Lock off
pub const KEY_DOWN: u16 = 0xFF54;
/// Page Up      / also Numpad 9 if Num Lock off
pub const KEY_PAGE_UP: u16 = 0xFF55;
/// Page Down    / also Numpad 3 if Num Lock off
pub const KEY_PAGE_DOWN: u16 = 0xFF56;
/// End          / also Numpad 1 if Num Lock off
pub const KEY_END: u16 = 0xFF57;
/// Insert       / also Numpad 0 if Num Lock off
pub const KEY_INSERT: u16 = 0xFF63;
/// Delete       / also Numpad Decimal if Num Lock off
pub const KEY_DELETE: u16 = 0xFFFF;
/// (numpad) Enter
pub const KEY_KP_ENTER: u16 = 0xFF8D;
/// (numpad) | * |
pub const KEY_KP_MULTIPLY: u16 = 0xFFAA;
/// (numpad) | + |
pub const KEY_KP_ADD: u16 = 0xFFAB;
/// (numpad) | - |
pub const KEY_KP_SUBTRACT: u16 = 0xFFAD;
/// (numpad) | . |
pub const KEY_KP_DECIMAL: u16 = 0xFFAE;
/// (numpad) | / |
pub const KEY_KP_DIVIDE: u16 = 0xFFAF;
pub const KEY_KP_0: u16 = 0xFFB0;
pub const KEY_KP_1: u16 = 0xFFB1;
pub const KEY_KP_2: u16 = 0xFFB2;
pub const KEY_KP_3: u16 = 0xFFB3;
pub const KEY_KP_4: u16 = 0xFFB4;
pub const KEY_KP_5: u16 = 0xFFB5;
pub const KEY_KP_6: u16 = 0xFFB6;
pub const KEY_KP_7: u16 = 0xFFB7;
pub const KEY_KP_8: u16 = 0xFFB8;
pub const KEY_KP_9: u16 = 0xFFB9;
pub const KEY_F1: u16 = 0xFFBE;
pub const KEY_F2: u16 = 0xFFBF;
pub const KEY_F3: u16 = 0xFFC0;
pub const KEY_F4: u16 = 0xFFC1;
pub const KEY_F5: u16 = 0xFFC2;
pub const KEY_F6: u16 = 0xFFC3;
pub const KEY_F7: u16 = 0xFFC4;
pub const KEY_F8: u16 = 0xFFC5;
pub const KEY_F9: u16 = 0xFFC6;
pub const KEY_F10: u16 = 0xFFC7;
pub const KEY_F11: u16 = 0xFFC8;
pub const KEY_F12: u16 = 0xFFC9;
/// Left shift
pub const KEY_SHIFT_L: u16 = 0xFFE1;
/// Right shift
pub const KEY_SHIFT_R: u16 = 0xFFE2;
/// Left control
pub const KEY_CONTROL_L: u16 = 0xFFE3;
/// Right control
pub const KEY_CONTROL_R: u16 = 0xFFE4;
/// Left alt
pub const KEY_ALT_L: u16 = 0xFFE9;
/// Right alt
pub const KEY_ALT_R: u16 = 0xFFEA;
/// Left super, Left Win
pub const KEY_SUPER_L: u16 = 0xFFEB;
/// Right super, Right Win
pub const KEY_SUPER_R: u16 = 0xFFEC;

// ---- KeyModifier ----
pub const ANY_MODIFIERS: u16 = 0xFFF0;
pub const NO_MODIFIERS: u16 = 0xFFF1;
pub const MODIFIER_SHIFT: u16 = 0xFFF2;
pub const MODIFIER_CONTROL: u16 = 0xFFF3;
pub const MODIFIER_ALT: u16 = 0xFFF4;
pub const MODIFIER_ONLYSHIFT: u16 = 0xFFF5;
pub const MODIFIER_ONLYCONTROL: u16 = 0xFFF6;
pub const MODIFIER_ONLYALT: u16 = 0xFFF7;
