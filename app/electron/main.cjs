const { app, BrowserWindow } = require("electron");
const path = require("path");
const { spawn } = require("child_process");
const http = require("http");

let mainWindow = null;
let pyProc = null;

function waitForBackend(url, retries = 40) {
  return new Promise((resolve) => {
    const attempt = (left) => {
      http
        .get(url, (res) => {
          if (res.statusCode === 200) return resolve(true);
          if (left <= 0) return resolve(false);
          setTimeout(() => attempt(left - 1), 250);
        })
        .on("error", () => {
          if (left <= 0) return resolve(false);
          setTimeout(() => attempt(left - 1), 250);
        });
    };
    attempt(retries);
  });
}

function startPythonBackend() {
  const rootDir = path.resolve(__dirname, "..", "..");
  const pythonExe = path.join(rootDir, ".venv", "Scripts", "python.exe");
  const backendScript = path.join(rootDir, "backend", "main.py");

  pyProc = spawn(pythonExe, [backendScript], {
    cwd: path.join(rootDir, "backend"),
    stdio: "ignore",
    windowsHide: true,
  });
}

async function createWindow() {
  startPythonBackend();
  await waitForBackend("http://127.0.0.1:8765/api/health");

  mainWindow = new BrowserWindow({
    width: 1480,
    height: 920,
    minWidth: 1200,
    minHeight: 760,
    backgroundColor: "#F4F5F7",
    title: "DexArm Vision Studio",
    autoHideMenuBar: true,
    webPreferences: {
      nodeIntegration: false,
      contextIsolation: true,
    },
  });

  const devUrl = process.env.VITE_DEV_SERVER_URL;
  if (devUrl) {
    await mainWindow.loadURL(devUrl);
  } else {
    await mainWindow.loadFile(path.join(__dirname, "..", "dist", "index.html"));
  }
}

app.whenReady().then(createWindow);

app.on("window-all-closed", () => {
  if (pyProc && !pyProc.killed) {
    try {
      pyProc.kill();
    } catch {}
  }
  if (process.platform !== "darwin") {
    app.quit();
  }
});

app.on("before-quit", () => {
  if (pyProc && !pyProc.killed) {
    try {
      pyProc.kill();
    } catch {}
  }
});
