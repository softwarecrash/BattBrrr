(() => {
  const el = document.getElementById("fwFooter");
  if (!el) return;

  fetch("/info.json", { cache: "no-store" })
    .then((r) => (r.ok ? r.json() : null))
    .then((j) => {
      if (!j || !j.version) return;
      const board = j.variant === "wemos_d1_mini32" ? "Wemos D1 Mini32" :
                    j.variant === "esp32c3" ? "ESP32-C3" : j.variant;
      el.textContent = ["Firmware v" + j.version, board || j.chip]
        .filter(Boolean).join(" · ");
      const target = document.getElementById("otaTarget");
      if (target && j.variant) {
        target.textContent = "Chip: " + j.chip + " · OTA file: *_" + j.variant + "_V*.bin.ota";
      }
    })
    .catch(() => {});
})();
