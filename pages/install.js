const board = document.getElementById("board");
const download = document.getElementById("download");
const installer = document.querySelector("esp-web-install-button");
const connect = installer.querySelector("button");

function updateSelection() {
  const option = board.selectedOptions[0];
  const selected = Boolean(option.value);
  connect.disabled = !selected || !installer.matches(":defined");
  download.hidden = !selected;
  if (selected) {
    installer.setAttribute("manifest", option.value);
    download.href = option.dataset.zip;
  } else {
    installer.removeAttribute("manifest");
    download.removeAttribute("href");
  }
}

board.addEventListener("change", updateSelection);
updateSelection();
try {
  await import("./esp-web-tools/install-button.js");
  updateSelection();
} catch {
  installer.hidden = true;
  document.getElementById("error").hidden = false;
}
