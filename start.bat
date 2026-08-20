@echo off
echo Starting AquaShield R4 Backend and Frontend Servers...
start cmd /k "cd server && npm start"
start cmd /k "cd client && npm run dev"
echo Both servers have been launched in separate windows!
pause
