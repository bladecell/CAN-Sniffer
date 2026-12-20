import { MAX_PID_FORMULA_LENGTH, MAX_PID_NAME_LENGTH } from "$lib/pidValidation";

/** Pure form rules for PID editing (no store state), so they can be unit-tested. */

export function isValidHex(input: string): boolean {
  // 1. Must strictly start with "0x" or "0X"
  if (!/^0x/i.test(input)) return false;

  // 2. Remove "0x" prefix to validate the rest
  const cleanHex = input.replace(/^0x/i, "");

  // 4. Regex: Ensure it contains only valid hex characters (0-9, a-f)
  // and is not empty.
  const hexRegex = /^[0-9a-fA-F]+$/;
  if (!hexRegex.test(cleanHex)) return false;

  // 5. Size check: Max 4 chars (2 bytes)
  if (cleanHex.length > 4) return false;

  // 6. Value check: Ensure it's not negative
  const val = parseInt(cleanHex, 16);
  if (isNaN(val) || val < 0) return false;

  return true;
}

export function isValidName(input: string): boolean {
  if (!input) return false;
  if (input.length > MAX_PID_NAME_LENGTH) return false;
  return /^[0-9A-Za-z\-\(\)_.,\/*+ ]+$/.test(input);
}

export function isValidDescription(input: string): boolean {
  if (!input) return true;
  if (input.length > 256) return false;
  return /^[0-9A-Za-z\-\(\)_.,\/*+ ]+$/.test(input);
}

export function isModeValidForPid(pidInput: string, modeInput: string): boolean {
  if (!modeInput) return false; // Mode is strictly required

  // If PID hasn't been validly entered yet, just assume mode is fine for now
  if (!isValidHex(pidInput)) return true;

  const cleanHex = pidInput.replace(/^0x/i, "");
  const pidVal = parseInt(cleanHex, 16);

  // PIDs 0x00-0xFF -> ONLY Current Data (0x01)
  if (pidVal <= 0xFF) {
    return modeInput === "0x01";
  } else {
    // Larger PIDs -> Everything EXCEPT Current Data
    return modeInput !== "0x01";
  }
}

export function isLengthValidForPid(pidInput: string, lengthInput: number | undefined, modeInput?: string): boolean {
  if (modeInput === "0x45") return true; // Derived data doesn't use length
  if (lengthInput === undefined) return false;
  if (!isValidHex(pidInput)) return true;

  const cleanHex = pidInput.replace(/^0x/i, "");
  const pidVal = parseInt(cleanHex, 16);

  if (pidVal <= 0xFF) {
    return lengthInput === 2;
  } else {
    return lengthInput === 3;
  }
}

export function isIdValidForMode(modeInput: string, idInput: string): boolean {
  if (!idInput) return false;
  if (!isValidHex(idInput)) return false;

  const cleanHex = idInput.replace(/^0x/i, "");
  const idVal = parseInt(cleanHex, 16);

  if (modeInput === "0x01" || modeInput === "0x45") {
    return idVal === 0x7DF;
  } else if (modeInput === "0x22") {
    return idVal >= 0x700 && idVal <= 0x7FF;
  }

  return true;
}

const MATH_FUNCTIONS = "abs acos asin atan atan2 ceil cos cosh e exp fac floor ln log log10 ncr npr pi pow sin sinh sqrt tan tanh".split(" ");
const CONSTANTS = ["pi", "e"]; // 0-arity, parentheses optional
const BYTE_FUNCTIONS = ["getBit", "bitMask"];
const PID_FUNCTIONS = ["getPID", "getPIDRaw"];
// One token per match: hex or decimal number, identifier, operator or paren, comma, whitespace.
const FORMULA_TOKEN = /\s+|0[xX][0-9a-fA-F]+|(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?|[A-Za-z_]\w*|[-+*/%^(),]/y;

/** Token and paren check only, not a parser. The firmware's TinyExpr is the real validator. */
export function isValidFormula(modeInput: string, formula: string): boolean {
  if (!formula) return false;
  if (formula.length > MAX_PID_FORMULA_LENGTH) return false;

  const derived = modeInput === "0x45";
  if (modeInput && !derived && modeInput !== "0x01" && modeInput !== "0x22") return false;
  // Derived PIDs have no reply bytes (A-D are 0) and read other PIDs; mode 0x01/0x22 PIDs read their own bytes.
  const variables = derived ? [] : ["A", "B", "C", "D"];
  const functions = new Set([...MATH_FUNCTIONS, ...BYTE_FUNCTIONS, ...(derived ? PID_FUNCTIONS : [])]);

  let depth = 0;
  let wantOperand = true;
  let prev = "";
  let prevIsFunction = false;
  let emptyCallOpen = false;
  let pos = 0;
  while (pos < formula.length) {
    FORMULA_TOKEN.lastIndex = pos;
    const m = FORMULA_TOKEN.exec(formula);
    if (!m) return false;
    pos = FORMULA_TOKEN.lastIndex;
    const t = m[0];
    if (/^\s/.test(t)) continue;
    const before = prev;
    const afterFunction = prevIsFunction;
    prev = t;
    prevIsFunction = false;
    if (/^[A-Za-z_]/.test(t)) {
      if (!wantOperand) return false;
      const called = /^\s*\(/.test(formula.slice(pos));
      if (functions.has(t) && (called || CONSTANTS.includes(t))) {
        if (called) prevIsFunction = true;
        else wantOperand = false;
      } else if (!variables.includes(t)) return false;
      else wantOperand = false;
    } else if (/^[\d.]/.test(t)) {
      if (!wantOperand) return false;
      wantOperand = false;
    } else if (t === "(") {
      if (!wantOperand) return false;
      depth++;
      emptyCallOpen = afterFunction;
    } else if (t === ")") {
      // an operand is still wanted only in an empty call such as pi()
      if (--depth < 0 || (wantOperand && !(before === "(" && emptyCallOpen))) return false;
      wantOperand = false;
    } else if (t === ",") {
      if (wantOperand || depth === 0) return false;
      wantOperand = true;
    } else if (wantOperand) {
      if (t !== "-" && t !== "+") return false;
    } else wantOperand = true;
  }
  return depth === 0 && !wantOperand;
}

/** Message for the Length field, or "" when it is valid. Derived PIDs take no length. */
export function lengthError(pidInput: string, lengthInput: number | undefined, modeInput?: string): string {
  if (modeInput === "0x45") return "";
  if (lengthInput === undefined) return "Enter the length";
  return isLengthValidForPid(pidInput, lengthInput, modeInput) ? "" : "PIDs up to 0xFF need 2 bytes, others 3";
}
