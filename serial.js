"use strict";

// At most one pending write. A busy port drops a scan instead of queuing stale data.
const SerialLink = (() => {
  let port, reader, writer, pending, reading;
  let state = "closed";
  let sent = 0, confirmed = 0;
  const button = document.getElementById("connect");
  const status = document.getElementById("serialStatus");

  function show(message) {
    button.disabled = state === "opening" || state === "closing";
    button.textContent = state === "open" ? "Bağlantıyı kes" : "ESP32 bağla";
    status.textContent = message;
  }

  async function close(message) {
    if (state !== "open") return;
    state = "closing";
    show("Bağlantı kapatılıyor…");
    await Promise.allSettled([reader.cancel(), writer.abort(), reading, pending]);
    reader.releaseLock();
    writer.releaseLock();
    try {
      await port.close();
    } catch {
      message = "Port kapatılamadı";
    }
    port = reader = writer = null;
    state = "closed";
    show(message);
  }

  async function readAcks() {
    let buffer = "";
    const decoder = new TextDecoder();
    while (state === "open") {
      const { value, done } = await reader.read();
      if (done) break;
      buffer += decoder.decode(value, { stream: true });
      const lines = buffer.split("\n");
      buffer = lines.pop().slice(-64);
      for (const line of lines) {
        if (/^LDR2 OK \d+\r?$/.test(line)) confirmed++;
      }
    }
  }

  async function connect() {
    if (state === "open") return close("Bağlantı kesildi");
    if (state !== "closed") return;
    if (!navigator.serial) return show("Chrome veya Edge ile aç");
    state = "opening";
    show("USB portunu seç…");
    try {
      port = await navigator.serial.requestPort();
      await port.open({ baudRate: 921600 });
      writer = port.writable.getWriter();
      reader = port.readable.getReader();
      sent = confirmed = 0;
      state = "open";
      show("ESP32 yanıtı bekleniyor…");
      reading = readAcks().then(
        () => { close("USB bağlantısı kesildi"); },
        () => { close("USB okuma hatası"); }
      );
    } catch (error) {
      writer?.releaseLock();
      if (port?.readable || port?.writable) await port.close().catch(() => {});
      port = writer = null;
      state = "closed";
      show(error.name === "NotFoundError" ? "Port seçilmedi" : "Port açılamadı");
    }
  }

  function send(distances, sequence, milliseconds) {
    if (state !== "open" || pending) return;
    pending = writer.write(Lidar.packet(distances, sequence, milliseconds))
      .then(() => {
        sent++;
        if (state === "open") show("Gönderilen " + sent + " · Onaylanan " + confirmed);
      })
      .catch(() => { close("USB yazma hatası"); })
      .finally(() => { pending = null; });
  }

  button.onclick = connect;
  return { send };
})();
