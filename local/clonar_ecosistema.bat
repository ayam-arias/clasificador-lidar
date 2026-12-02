@echo off
chcp 65001 >nul
rem Clona (o actualiza) los visualizadores GeoIAN junto a clasificador-lidar para usarlos sin internet.
cd /d "%~dp0..\.."
where git >nul 2>nul || (echo [!] Instala Git desde https://git-scm.com/download/win & pause & exit /b 1)
for %%R in (clasificador-lidar visor-bim mensuralab gnss-cti00335 tbc-cti00335 fotogrametria-aerocursos monitor-sinluz ayam-arias.github.io) do (
  if exist "%%R\.git" ( echo Actualizando %%R & git -C "%%R" pull --ff-only ) else ( echo Clonando %%R & git clone https://github.com/ayam-arias/%%R.git )
)
echo.
echo Listo. Ejecuta clasificador-lidar\local\iniciar_local.bat
pause
