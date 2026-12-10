# Data sources

Downloaded 2026-12-10 by `fetch_data.py`.

| Data | Source | In the repo? |
|---|---|---|
| Static and wind-tunnel measurements, APC Thin Electric 12x6, 14x7, 16x8 | UIUC Propeller Data Site, volume 4 (O. Dantsker, J. B. Brandt, M. S. Selig et al.), https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html | yes, `data/uiuc/` |
| Blade geometry (PE0 files): chord, blade angle, thickness and airfoils at each station | APC Propellers, technical file downloads, archive `PE0-FILES_WEB-202602.zipx`, https://www.apcprop.com/technical-information/file-downloads/ | no, fetched into `data/apc/` |
| Eppler E63 airfoil coordinates | UIUC Airfoil Coordinates Database, https://m-selig.ae.illinois.edu/ads/coord/e63.dat | yes, `data/airfoils/` |

The UIUC static files give CT and CP against RPM at zero airspeed. The wind-tunnel files give J, CT, CP and efficiency at a fixed RPM (in the file name). CT = T / (rho n^2 D^4), CP = P / (rho n^3 D^5), J = V / (n D), n in revolutions per second.
