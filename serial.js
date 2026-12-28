"use strict";

// At most one pending write. A busy port drops a scan instead of queuing stale data.
const SerialLink = (() => {
  let port, reader, writer, pending, reading;
  let state = "closed";
  let sent = 0, confirmed = 0, command, receivedAt;
  const outstanding = new Map();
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
    invalidate();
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

  function invalidate() {
    command = null;
    outstanding.clear();
  }

  function current() {
    if (state !== "open" || !command || performance.now() - receivedAt > 200) return null;
    return command;
  }

  async function readCommands() {
    const buffer = new Uint8Array(64);
    let used = 0;
    while (state === "open") {
      const { value, done } = await reader.read();
      if (done) break;
      for (const byte of value) {
        if (!used && byte !== 86) continue;
        buffer[used++] = byte;
        // VCU3 replies are longer than VCU2 ones.
        const length = used > 3 && buffer[3] === 51 ? 64 : 56;
        if (used < length) continue;
        const decoded = Lidar.decodeCommand(buffer.subarray(0, length));
        if (!decoded) {
          const next = buffer.indexOf(86, 1);
          used = next < 0 || next >= length ? 0 : length - next;
          if (used) buffer.copyWithin(0, next);
          continue;
        }
        used = 0;
        const sentAt = outstanding.get(decoded.sequence);
        if (sentAt === undefined || performance.now() - sentAt > 200) continue;
        for (const id of outstanding.keys()) {
          outstanding.delete(id);
          if (id === decoded.sequence) break;
        }
        command = decoded;
        receivedAt = sentAt;
        confirmed++;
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
      reading = readCommands().then(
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

  function send(distances, sequence, milliseconds, teamCar, motion, mission) {
    if (state !== "open" || pending) return;
    const now = performance.now();
    for (const [id, sentAt] of outstanding) {
      if (now - sentAt > 200) outstanding.delete(id);
    }
    outstanding.set(sequence, now);
    pending = writer.write(Lidar.packet(distances, sequence, milliseconds, teamCar, motion, mission))
      .then(() => {
        sent++;
        if (state === "open") show("Tarama " + sent + " · VCU komutu " + confirmed);
      })
      .catch(() => { close("USB yazma hatası"); })
      .finally(() => { pending = null; });
  }

  button.onclick = connect;
  return { send, current, invalidate };
})();
