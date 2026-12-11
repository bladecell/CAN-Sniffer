import { describe, expect, test } from "bun:test";
import { ApiError } from "./api";
import { otaErrorText } from "./otaMessages";

describe("otaErrorText", () => {
  test("shows the device's own reason for refusals", () => {
    expect(otaErrorText(new ApiError("A recording is running.", "OTA_REFUSED"), "firmware")).toBe("A recording is running.");
    expect(otaErrorText(new ApiError("Battery low.", "OTA_REJECTED"), "firmware")).toBe("Battery low.");
  });

  test("bad image names the file kind being sent", () => {
    expect(otaErrorText(new ApiError("HTTP 422", "OTA_BAD_IMAGE"), "firmware")).toBe("Not a valid firmware file.");
    expect(otaErrorText(new ApiError("HTTP 422", "OTA_BAD_IMAGE"), "www")).toBe("Not a valid web interface file.");
  });

  test("known codes map to short text, unknown codes keep the device message", () => {
    expect(otaErrorText(new ApiError("HTTP 409", "OTA_BUSY"), "www")).toBe("Another update is running.");
    expect(otaErrorText(new ApiError("HTTP 422", "OTA_BAD_CRC"), "www")).toBe("The file is damaged. Its checksum does not match.");
    expect(otaErrorText(new ApiError("Something new", "OTA_NEW"), "firmware")).toBe("Something new");
  });

  test("plain errors and non-errors still produce text", () => {
    expect(otaErrorText(new Error("No reply from the device."), "firmware")).toBe("No reply from the device.");
    expect(otaErrorText("boom", "www")).toBe("Update failed.");
  });
});
