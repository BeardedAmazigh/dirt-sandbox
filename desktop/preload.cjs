// Tells the game it runs as the desktop app (it then gives the soil simulation one more core).
const { contextBridge } = require('electron');
contextBridge.exposeInMainWorld('dirtDesktop', { desktop: true, platform: process.platform });
