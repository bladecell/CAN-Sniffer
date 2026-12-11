/**
 * The one request that cannot use fetch: fetch has no upload progress. Resolves to a Response, so callers
 * read it with the same parseJsonResponse as every other call. `makeXhr` is the test seam.
 */
export interface UploadOptions {
  authorization?: string | null;
  /** Bytes the device has received so far. */
  onProgress?: (sent: number) => void;
}

export function xhrUpload(
  url: string,
  body: Blob,
  { authorization, onProgress }: UploadOptions = {},
  makeXhr: () => XMLHttpRequest = () => new XMLHttpRequest(),
): Promise<Response> {
  return new Promise((resolve, reject) => {
    const xhr = makeXhr();
    const noReply = () => reject(new Error("No reply from the device."));
    xhr.open("POST", url);
    xhr.setRequestHeader("Content-Type", "application/octet-stream");
    if (authorization) xhr.setRequestHeader("Authorization", authorization);
    xhr.upload.onprogress = (event) => onProgress?.(event.loaded);
    xhr.onload = () => {
      try {
        resolve(new Response(xhr.responseText, { status: xhr.status, headers: { "Content-Type": "application/json" } }));
      } catch (e) {
        reject(e);
      }
    };
    xhr.onerror = noReply;
    xhr.onabort = noReply;
    xhr.send(body);
  });
}
