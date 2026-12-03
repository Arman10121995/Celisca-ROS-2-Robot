| Fault | Localization | Backends | Runs | Recovered | Not recovered | Recording ended | Recovery median / max (s) | Median peak error during fault (m / deg) |
|---|---|---|---|---|---|---|---|---|
| noise-dropout | AMCL | 1 backend | 3 | whole mission | — | — | — | 0.12 / 2 |
| occlusion-window | AMCL | 1 backend | 3 | 3 | 0 | 0 | 0.1 / 0.1 | 0.14 / 2 |
| bias-window | AMCL | 1 backend | 3 | 3 | 0 | 0 | 0.1 / 0.2 | 0.13 / 2 |
| blackout-window | AMCL | 1 backend | 3 | 3 | 0 | 0 | 10.7 / 10.8 | 0.29 / 4 |
| scan-delay | AMCL | 4 backends | 12 | 12 | 0 | 0 | 0.0 / 0.1 | 0.12 / 2 |
| near-outliers | AMCL | 4 backends | 12 | 11 | 0 | 1 | 0.1 / 0.1 | 0.13 / 2 |
| phantom-near | AMCL | 4 backends | 15 | 9 | 3 | 3 | 21.3 / 70.7 | 1.01 / 18 |
| phantom-near | relocalization (0.6 trigger) | 2 backends | 6 | 4 | 0 | 2 | 1.7 / 1.7 | 1.02 / 16 |
| phantom-near | relocalization (0.8 trigger) | 2 backends | 6 | 5 | 0 | 1 | 1.7 / 3.2 | 0.97 / 16 |
| wheel-dropout | AMCL | 4 backends | 12 | 12 | 0 | 0 | 0.1 / 0.7 | 0.12 / 2 |
| wheel-bias | AMCL | 4 backends | 12 | 11 | 0 | 1 | 6.0 / 13.9 | 0.92 / 7 |
| gyro-bias | AMCL | 4 backends | 15 | 8 | 5 | 2 | 31.3 / 51.3 | 0.17 / 51 |
| gyro-bias | AMCL random-particle recovery | 1 backend | 3 | 1 | 1 | 1 | 27.8 / 27.8 | 0.17 / 50 |
| gyro-bias | relocalization (0.6 trigger) | 4 backends | 16 | 15 | 1 | 0 | 1.2 / 29.2 | 0.14 / 20 |
| gyro-bias | relocalization (0.8 trigger) | 4 backends | 12 | 12 | 0 | 0 | 0.4 / 7.1 | 0.17 / 14 |
