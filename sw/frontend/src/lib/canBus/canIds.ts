// CAN id helpers for the CAN Bus page. An id is `(id, ext)`: standard ids are 11 bits, extended 29.

/** Map key that keeps a standard and an extended id with the same number apart. */
export function idKey(id: number, ext: boolean): number {
  return ext ? (id | 0x80000000) >>> 0 : id;
}

/** Hex as shown in the table: 3 digits standard, 8 extended. */
export function formatId(id: number, ext: boolean): string {
  return id.toString(16).toUpperCase().padStart(ext ? 8 : 3, "0");
}

/** An id as shown in the ID list and ID details: formatId with a 0x prefix. */
export const displayId = (id: number, ext: boolean): string => `0x${formatId(id, ext)}`;

/** Filter text against an id: spaces, case and a leading 0x are ignored; empty matches every id. */
export function idMatches(id: number, ext: boolean, text: string): boolean {
  const needle = text.replace(/\s/g, "").toUpperCase().replace(/^0X/, "");
  return formatId(id, ext).includes(needle);
}

/** OBD requests (0x7DF functional, 0x7E0-0x7E7 physical, 18DB33F1 extended functional) and responses. */
export function isObdId(id: number, ext: boolean): boolean {
  if (ext) return id === 0x18db33f1 || (id & 0xffffff00) === 0x18daf100 || (id & 0xffff00ff) === 0x18da00f1;
  return id === 0x7df || (id >= 0x7e0 && id <= 0x7ef);
}

/**
 * Request id an ECU answers, when the id follows the OBD response pattern: 0x7E8-0x7EF (request 0x7E0-0x7E7)
 * or 18DAF1xx (request 18DAxxF1). Null for every other id. Passive: nothing is sent.
 */
export function ecuRequestId(id: number, ext: boolean): number | null {
  if (!ext) return id >= 0x7e8 && id <= 0x7ef ? id - 8 : null;
  if ((id & 0xffffff00) !== 0x18daf100) return null;
  return 0x18da00f1 | ((id & 0xff) << 8);
}

/** True for an id that follows the OBD response pattern (an ECU answering). */
export const isEcuId = (id: number, ext: boolean): boolean => ecuRequestId(id, ext) !== null;

/** Sub line of an id row: the request an ECU answers, else the name, else the id kind. */
export function idSub(id: number, ext: boolean, name: string): string {
  const request = ecuRequestId(id, ext);
  return request !== null ? `request ${displayId(request, ext)}` : name || (ext ? "extended" : "standard");
}

export function hexBytes(data: ArrayLike<number>): string {
  let out = "";
  for (let i = 0; i < data.length; i++) out += (i ? " " : "") + data[i].toString(16).toUpperCase().padStart(2, "0");
  return out;
}

/** Colour slot 1..5 (the --c1..--c5 tokens) for an id key, so one id keeps its colour in the list and the table. */
export function idColorIndex(key: number): number {
  return (key % 5) + 1;
}
