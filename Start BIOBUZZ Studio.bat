@echo off
cd /d "%~dp0"
node scripts\sync-mine.mjs
curl -s -o nul http://localhost:4180/ && (start "" http://localhost:4180/ & exit /b)
if not exist node_modules call npm install
if not exist dist call npm run build
echo Close this window to stop the app.
call npx vite preview --port 4180 --strictPort --open
pause
