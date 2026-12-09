# Geometry vs uniform rescan stations — executed comparison

720 route outcomes; 120 paired scene/seed/noise/protocol cases; all failed routes retained. Original manual targets and feature evaluation regions match across schedules. All duplicate manual controls agree exactly. Maximum absolute F1 difference from previously committed uniform run: 0.

## Final map quality: all paired routes

| Protocol | Noise | N | Geometry active F1 | Uniform active F1 | Delta | W/T/L | Feature F1 delta | Geometry active - stationary | Geometry active - manual |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| live3 | all | 60 | 0.4567 | 0.4484 | +0.0084 | 34/0/26 | +0.0665 | -0.0557 | +0.0279 |
| live3 | nominal | 30 | 0.5288 | 0.4919 | +0.0369 | 21/0/9 | +0.1066 | -0.0304 | +0.0629 |
| live3 | stress | 30 | 0.3847 | 0.4048 | -0.0201 | 13/0/17 | +0.0265 | -0.0810 | -0.0071 |
| legacy7 | all | 60 | 0.4867 | 0.4438 | +0.0429 | 40/0/20 | +0.0849 | -0.0565 | +0.0051 |
| legacy7 | nominal | 30 | 0.5538 | 0.5024 | +0.0514 | 23/0/7 | +0.1176 | -0.0349 | +0.0345 |
| legacy7 | stress | 30 | 0.4196 | 0.3852 | +0.0344 | 17/0/13 | +0.0521 | -0.0781 | -0.0244 |

## Per-scene results (both noise profiles)

| Protocol | Scene | Manual F1 | Uniform active | Geometry stationary | Geometry active | Geometry - uniform active | Feature F1 delta | Geometry true returns / started |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| live3 | room | 0.5294 | 0.4924 | 0.5759 | 0.5344 | +0.0420 | +0.0282 | 9/30 |
| live3 | box | 0.4985 | 0.5360 | 0.6454 | 0.5945 | +0.0585 | +0.1728 | 13/30 |
| live3 | L | 0.3522 | 0.4058 | 0.4559 | 0.3816 | -0.0242 | +0.1366 | 9/30 |
| live3 | T | 0.4473 | 0.4956 | 0.5143 | 0.4417 | -0.0539 | -0.0324 | 10/30 |
| live3 | slant | 0.3515 | 0.3468 | 0.3955 | 0.3867 | +0.0399 | +0.0555 | 9/30 |
| live3 | staggered | 0.3941 | 0.4135 | 0.4875 | 0.4014 | -0.0121 | +0.0386 | 12/30 |
| legacy7 | room | 0.5770 | 0.5346 | 0.6292 | 0.5724 | +0.0378 | -0.0373 | 9/30 |
| legacy7 | box | 0.5446 | 0.5157 | 0.6955 | 0.6494 | +0.1336 | +0.2821 | 11/30 |
| legacy7 | L | 0.4049 | 0.3954 | 0.4786 | 0.3884 | -0.0070 | +0.1300 | 8/30 |
| legacy7 | T | 0.4938 | 0.4377 | 0.5327 | 0.4939 | +0.0562 | +0.0896 | 8/30 |
| legacy7 | slant | 0.3947 | 0.3574 | 0.4166 | 0.3655 | +0.0081 | -0.0207 | 17/30 |
| legacy7 | staggered | 0.4747 | 0.4219 | 0.5067 | 0.4506 | +0.0286 | +0.0656 | 16/30 |

## Cost and integrity

| Protocol | Schedule | Group | N | F1 | Feature F1 | Known % | Ghost | False free | XY RMSE cm | Extra frames | Extra seconds | True returns / started | Complete | Contacts |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| live3 | uniform | manual | 60 | 0.4288 | 0.4588 | 39.3 | 60.7 | 53.7 | 12.2 | 0.0 | 0.0 | 0/0 | 60/60 | 0 |
| live3 | uniform | stationary | 60 | 0.4587 | 0.5077 | 43.3 | 75.8 | 71.1 | 14.6 | 29.1 | 157.5 | 86/177 | 60/60 | 0 |
| live3 | uniform | active | 60 | 0.4484 | 0.4964 | 44.6 | 84.8 | 88.6 | 25.2 | 29.1 | 187.4 | 60/180 | 60/60 | 0 |
| live3 | geometry | manual | 60 | 0.4288 | 0.4588 | 39.3 | 60.7 | 53.7 | 12.2 | 0.0 | 0.0 | 0/0 | 60/60 | 0 |
| live3 | geometry | stationary | 60 | 0.5124 | 0.6025 | 46.9 | 65.5 | 67.1 | 13.0 | 34.3 | 187.7 | 69/180 | 60/60 | 0 |
| live3 | geometry | active | 60 | 0.4567 | 0.5629 | 46.2 | 87.5 | 95.4 | 29.1 | 34.3 | 216.0 | 62/180 | 60/60 | 0 |
| legacy7 | uniform | manual | 60 | 0.4816 | 0.5218 | 48.1 | 108.2 | 60.4 | 12.2 | 0.0 | 0.0 | 0/0 | 60/60 | 0 |
| legacy7 | uniform | stationary | 60 | 0.4992 | 0.5517 | 49.9 | 113.0 | 68.0 | 13.7 | 27.4 | 149.0 | 92/179 | 60/60 | 0 |
| legacy7 | uniform | active | 60 | 0.4438 | 0.4847 | 49.5 | 137.6 | 111.9 | 30.6 | 27.4 | 187.2 | 53/180 | 59/60 | 1 |
| legacy7 | geometry | manual | 60 | 0.4816 | 0.5218 | 48.1 | 108.2 | 60.4 | 12.2 | 0.0 | 0.0 | 0/0 | 60/60 | 0 |
| legacy7 | geometry | stationary | 60 | 0.5432 | 0.6194 | 51.8 | 103.9 | 70.4 | 12.8 | 30.6 | 167.8 | 76/170 | 60/60 | 0 |
| legacy7 | geometry | active | 60 | 0.4867 | 0.5696 | 51.3 | 129.2 | 103.4 | 25.8 | 30.6 | 202.6 | 69/180 | 60/60 | 0 |

## Local feature gains: pre/post at scheduled stations

Before/after deltas are defined only for reached stations. Count all planned stations and show actual starts. The final ROI comparison above retains failures. Stationary and active may have different costs or initial maps.

| Protocol | Scene | Feature | Schedule | Group | Reached / planned | Started | Mean local ΔF1 | Mean final feature F1 |
|---|---|---|---|---|---:|---:|---:|---:|
| live3 | room | straight wall control | uniform | stationary | 10/10 | 10 | +0.0469 | 0.6577 |
| live3 | room | straight wall control | uniform | active | 10/10 | 10 | +0.0959 | 0.5514 |
| live3 | room | straight wall control | geometry | stationary | 10/10 | 10 | +0.0105 | 0.6598 |
| live3 | room | straight wall control | geometry | active | 10/10 | 10 | +0.2176 | 0.6149 |
| live3 | room | far corner approach | uniform | stationary | 10/10 | 10 | +0.0337 | 0.5990 |
| live3 | room | far corner approach | uniform | active | 10/10 | 10 | +0.0579 | 0.5327 |
| live3 | room | far corner approach | geometry | stationary | 10/10 | 10 | +0.0439 | 0.5258 |
| live3 | room | far corner approach | geometry | active | 10/10 | 10 | +0.0606 | 0.4818 |
| live3 | room | opposite corner approach | uniform | stationary | 10/10 | 10 | +0.0001 | 0.3980 |
| live3 | room | opposite corner approach | uniform | active | 10/10 | 10 | +0.0805 | 0.2160 |
| live3 | room | opposite corner approach | geometry | stationary | 10/10 | 10 | +0.0389 | 0.3960 |
| live3 | room | opposite corner approach | geometry | active | 10/10 | 10 | +0.0670 | 0.2769 |
| live3 | box | lower-left obstacle corner | uniform | stationary | 10/10 | 10 | -0.0046 | 0.3839 |
| live3 | box | lower-left obstacle corner | uniform | active | 10/10 | 10 | +0.0026 | 0.3908 |
| live3 | box | lower-left obstacle corner | geometry | stationary | 10/10 | 10 | +0.4142 | 0.7499 |
| live3 | box | lower-left obstacle corner | geometry | active | 10/10 | 10 | +0.3832 | 0.6440 |
| live3 | box | upper-right obstacle corner | uniform | stationary | 10/10 | 10 | +0.1754 | 0.3963 |
| live3 | box | upper-right obstacle corner | uniform | active | 10/10 | 10 | +0.2830 | 0.5458 |
| live3 | box | upper-right obstacle corner | geometry | stationary | 10/10 | 10 | +0.6338 | 0.9021 |
| live3 | box | upper-right obstacle corner | geometry | active | 10/10 | 10 | +0.5466 | 0.6975 |
| live3 | box | upper-left obstacle corner | uniform | stationary | 10/10 | 10 | +0.1090 | 0.4913 |
| live3 | box | upper-left obstacle corner | uniform | active | 10/10 | 10 | +0.1153 | 0.5749 |
| live3 | box | upper-left obstacle corner | geometry | stationary | 10/10 | 10 | +0.3804 | 0.7804 |
| live3 | box | upper-left obstacle corner | geometry | active | 10/10 | 10 | +0.1075 | 0.5088 |
| live3 | L | horizontal inner wall | uniform | stationary | 10/10 | 10 | +0.3369 | 0.5451 |
| live3 | L | horizontal inner wall | uniform | active | 10/10 | 10 | +0.3348 | 0.5092 |
| live3 | L | horizontal inner wall | geometry | stationary | 10/10 | 10 | +0.0148 | 0.4997 |
| live3 | L | horizontal inner wall | geometry | active | 10/10 | 10 | +0.2074 | 0.6817 |
| live3 | L | inner elbow | uniform | stationary | 10/10 | 10 | +0.0478 | 0.2818 |
| live3 | L | inner elbow | uniform | active | 10/10 | 10 | +0.0598 | 0.3188 |
| live3 | L | inner elbow | geometry | stationary | 10/10 | 10 | +0.0823 | 0.4814 |
| live3 | L | inner elbow | geometry | active | 10/10 | 10 | +0.1271 | 0.3949 |
| live3 | L | vertical inner wall | uniform | stationary | 10/10 | 10 | +0.0656 | 0.2019 |
| live3 | L | vertical inner wall | uniform | active | 10/10 | 10 | +0.1502 | 0.2938 |
| live3 | L | vertical inner wall | geometry | stationary | 10/10 | 10 | +0.2159 | 0.3332 |
| live3 | L | vertical inner wall | geometry | active | 10/10 | 10 | +0.2252 | 0.4651 |
| live3 | T | junction entry | uniform | stationary | 10/10 | 10 | +0.4541 | 0.9400 |
| live3 | T | junction entry | uniform | active | 10/10 | 10 | +0.4113 | 0.8414 |
| live3 | T | junction entry | geometry | stationary | 10/10 | 10 | +0.3842 | 0.8953 |
| live3 | T | junction entry | geometry | active | 10/10 | 10 | +0.3712 | 0.8662 |
| live3 | T | left arm end | uniform | stationary | 10/10 | 10 | +0.0000 | 0.6997 |
| live3 | T | left arm end | uniform | active | 10/10 | 10 | +0.0000 | 0.7314 |
| live3 | T | left arm end | geometry | stationary | 10/10 | 10 | +0.1700 | 0.8610 |
| live3 | T | left arm end | geometry | active | 10/10 | 10 | +0.0486 | 0.7467 |
| live3 | T | right junction edge | uniform | stationary | 10/10 | 10 | +0.0298 | 0.8454 |
| live3 | T | right junction edge | uniform | active | 10/10 | 10 | +0.0327 | 0.8662 |
| live3 | T | right junction edge | geometry | stationary | 10/10 | 10 | -0.0120 | 0.7761 |
| live3 | T | right junction edge | geometry | active | 10/10 | 10 | +0.0181 | 0.7088 |
| live3 | slant | central slant obstacle tip | uniform | stationary | 10/10 | 9 | +0.1171 | 0.6735 |
| live3 | slant | central slant obstacle tip | uniform | active | 10/10 | 10 | +0.1896 | 0.7604 |
| live3 | slant | central slant obstacle tip | geometry | stationary | 10/10 | 10 | +0.0132 | 0.5972 |
| live3 | slant | central slant obstacle tip | geometry | active | 10/10 | 10 | +0.0918 | 0.6941 |
| live3 | slant | right slanted wall endpoint | uniform | stationary | 10/10 | 9 | +0.0000 | 0.0632 |
| live3 | slant | right slanted wall endpoint | uniform | active | 10/10 | 10 | +0.0000 | 0.1128 |
| live3 | slant | right slanted wall endpoint | geometry | stationary | 10/10 | 10 | +0.1152 | 0.2004 |
| live3 | slant | right slanted wall endpoint | geometry | active | 10/10 | 10 | +0.0639 | 0.1137 |
| live3 | slant | left slanted wall endpoint | uniform | stationary | 10/10 | 9 | +0.0334 | 0.2753 |
| live3 | slant | left slanted wall endpoint | uniform | active | 10/10 | 10 | +0.0000 | 0.1149 |
| live3 | slant | left slanted wall endpoint | geometry | stationary | 10/10 | 10 | +0.0540 | 0.2338 |
| live3 | slant | left slanted wall endpoint | geometry | active | 10/10 | 10 | +0.0664 | 0.3186 |
| live3 | staggered | front wall end | uniform | stationary | 10/10 | 10 | -0.0575 | 0.3475 |
| live3 | staggered | front wall end | uniform | active | 10/10 | 10 | -0.0474 | 0.3232 |
| live3 | staggered | front wall end | geometry | stationary | 10/10 | 10 | +0.1726 | 0.4969 |
| live3 | staggered | front wall end | geometry | active | 10/10 | 10 | +0.2200 | 0.4347 |
| live3 | staggered | far wall right end | uniform | stationary | 10/10 | 10 | +0.0294 | 0.6331 |
| live3 | staggered | far wall right end | uniform | active | 10/10 | 10 | +0.1378 | 0.6096 |
| live3 | staggered | far wall right end | geometry | stationary | 10/10 | 10 | +0.0792 | 0.6763 |
| live3 | staggered | far wall right end | geometry | active | 10/10 | 10 | +0.1272 | 0.4799 |
| live3 | staggered | back wall beyond front edge | uniform | stationary | 10/10 | 10 | +0.1183 | 0.5178 |
| live3 | staggered | back wall beyond front edge | uniform | active | 10/10 | 10 | +0.0570 | 0.5006 |
| live3 | staggered | back wall beyond front edge | geometry | stationary | 10/10 | 10 | +0.0261 | 0.7012 |
| live3 | staggered | back wall beyond front edge | geometry | active | 10/10 | 10 | +0.0613 | 0.6503 |
| legacy7 | room | straight wall control | uniform | stationary | 10/10 | 10 | +0.0160 | 0.6977 |
| legacy7 | room | straight wall control | uniform | active | 10/10 | 10 | +0.1415 | 0.6569 |
| legacy7 | room | straight wall control | geometry | stationary | 10/10 | 10 | +0.0159 | 0.6882 |
| legacy7 | room | straight wall control | geometry | active | 10/10 | 10 | +0.2482 | 0.6273 |
| legacy7 | room | far corner approach | uniform | stationary | 10/10 | 10 | -0.0004 | 0.6388 |
| legacy7 | room | far corner approach | uniform | active | 10/10 | 10 | +0.0735 | 0.5835 |
| legacy7 | room | far corner approach | geometry | stationary | 10/10 | 10 | -0.0002 | 0.6350 |
| legacy7 | room | far corner approach | geometry | active | 10/10 | 10 | +0.0221 | 0.5206 |
| legacy7 | room | opposite corner approach | uniform | stationary | 10/10 | 10 | -0.0015 | 0.4384 |
| legacy7 | room | opposite corner approach | uniform | active | 10/10 | 10 | +0.0257 | 0.3073 |
| legacy7 | room | opposite corner approach | geometry | stationary | 10/10 | 10 | +0.0000 | 0.4500 |
| legacy7 | room | opposite corner approach | geometry | active | 10/10 | 10 | +0.0245 | 0.2848 |
| legacy7 | box | lower-left obstacle corner | uniform | stationary | 10/10 | 10 | +0.0000 | 0.5152 |
| legacy7 | box | lower-left obstacle corner | uniform | active | 10/10 | 10 | +0.0036 | 0.3995 |
| legacy7 | box | lower-left obstacle corner | geometry | stationary | 10/10 | 10 | +0.4247 | 0.8195 |
| legacy7 | box | lower-left obstacle corner | geometry | active | 10/10 | 10 | +0.3990 | 0.6965 |
| legacy7 | box | upper-right obstacle corner | uniform | stationary | 10/10 | 10 | +0.1061 | 0.4748 |
| legacy7 | box | upper-right obstacle corner | uniform | active | 10/10 | 10 | +0.0581 | 0.4104 |
| legacy7 | box | upper-right obstacle corner | geometry | stationary | 10/10 | 10 | +0.5216 | 0.8389 |
| legacy7 | box | upper-right obstacle corner | geometry | active | 10/10 | 10 | +0.4641 | 0.7079 |
| legacy7 | box | upper-left obstacle corner | uniform | stationary | 10/10 | 10 | +0.0970 | 0.6371 |
| legacy7 | box | upper-left obstacle corner | uniform | active | 10/10 | 10 | +0.0749 | 0.3884 |
| legacy7 | box | upper-left obstacle corner | geometry | stationary | 10/10 | 10 | +0.3738 | 0.8179 |
| legacy7 | box | upper-left obstacle corner | geometry | active | 10/10 | 10 | +0.2222 | 0.5613 |
| legacy7 | L | horizontal inner wall | uniform | stationary | 10/10 | 10 | +0.3902 | 0.5728 |
| legacy7 | L | horizontal inner wall | uniform | active | 10/10 | 10 | +0.4057 | 0.5269 |
| legacy7 | L | horizontal inner wall | geometry | stationary | 10/10 | 10 | +0.0166 | 0.5350 |
| legacy7 | L | horizontal inner wall | geometry | active | 10/10 | 10 | +0.1394 | 0.6404 |
| legacy7 | L | inner elbow | uniform | stationary | 10/10 | 10 | +0.0053 | 0.2668 |
| legacy7 | L | inner elbow | uniform | active | 10/10 | 10 | +0.0265 | 0.1930 |
| legacy7 | L | inner elbow | geometry | stationary | 10/10 | 10 | +0.0817 | 0.4151 |
| legacy7 | L | inner elbow | geometry | active | 10/10 | 10 | +0.0517 | 0.4127 |
| legacy7 | L | vertical inner wall | uniform | stationary | 10/10 | 10 | +0.0455 | 0.2174 |
| legacy7 | L | vertical inner wall | uniform | active | 10/10 | 10 | +0.0160 | 0.1446 |
| legacy7 | L | vertical inner wall | geometry | stationary | 10/10 | 10 | +0.1473 | 0.3256 |
| legacy7 | L | vertical inner wall | geometry | active | 10/10 | 10 | +0.2943 | 0.3720 |
| legacy7 | T | junction entry | uniform | stationary | 10/10 | 10 | +0.2239 | 0.9181 |
| legacy7 | T | junction entry | uniform | active | 10/10 | 10 | +0.2105 | 0.7950 |
| legacy7 | T | junction entry | geometry | stationary | 10/10 | 10 | +0.2435 | 0.9173 |
| legacy7 | T | junction entry | geometry | active | 10/10 | 10 | +0.2354 | 0.8319 |
| legacy7 | T | left arm end | uniform | stationary | 10/10 | 10 | +0.0000 | 0.8298 |
| legacy7 | T | left arm end | uniform | active | 10/10 | 10 | +0.0000 | 0.8144 |
| legacy7 | T | left arm end | geometry | stationary | 10/10 | 10 | +0.0559 | 0.8809 |
| legacy7 | T | left arm end | geometry | active | 10/10 | 10 | +0.0593 | 0.8818 |
| legacy7 | T | right junction edge | uniform | stationary | 10/10 | 9 | +0.0160 | 0.8618 |
| legacy7 | T | right junction edge | uniform | active | 10/10 | 10 | +0.0030 | 0.6102 |
| legacy7 | T | right junction edge | geometry | stationary | 10/10 | 10 | -0.0099 | 0.8540 |
| legacy7 | T | right junction edge | geometry | active | 10/10 | 10 | -0.0005 | 0.7810 |
| legacy7 | slant | central slant obstacle tip | uniform | stationary | 10/10 | 10 | +0.2343 | 0.7072 |
| legacy7 | slant | central slant obstacle tip | uniform | active | 10/10 | 10 | +0.3241 | 0.8014 |
| legacy7 | slant | central slant obstacle tip | geometry | stationary | 10/10 | 0 | +0.0000 | 0.5173 |
| legacy7 | slant | central slant obstacle tip | geometry | active | 10/10 | 10 | +0.0000 | 0.5189 |
| legacy7 | slant | right slanted wall endpoint | uniform | stationary | 10/10 | 10 | +0.0000 | 0.1734 |
| legacy7 | slant | right slanted wall endpoint | uniform | active | 10/10 | 10 | +0.0000 | 0.1270 |
| legacy7 | slant | right slanted wall endpoint | geometry | stationary | 10/10 | 10 | +0.0422 | 0.1985 |
| legacy7 | slant | right slanted wall endpoint | geometry | active | 10/10 | 10 | +0.0345 | 0.1907 |
| legacy7 | slant | left slanted wall endpoint | uniform | stationary | 10/10 | 10 | +0.0038 | 0.2288 |
| legacy7 | slant | left slanted wall endpoint | uniform | active | 10/10 | 10 | +0.0243 | 0.1311 |
| legacy7 | slant | left slanted wall endpoint | geometry | stationary | 10/10 | 10 | +0.0098 | 0.2413 |
| legacy7 | slant | left slanted wall endpoint | geometry | active | 10/10 | 10 | +0.0538 | 0.2241 |
| legacy7 | staggered | front wall end | uniform | stationary | 10/10 | 10 | -0.0362 | 0.3864 |
| legacy7 | staggered | front wall end | uniform | active | 10/10 | 10 | -0.0949 | 0.3200 |
| legacy7 | staggered | front wall end | geometry | stationary | 10/10 | 10 | +0.0029 | 0.5236 |
| legacy7 | staggered | front wall end | geometry | active | 10/10 | 10 | +0.0746 | 0.4785 |
| legacy7 | staggered | far wall right end | uniform | stationary | 10/10 | 10 | +0.0012 | 0.6406 |
| legacy7 | staggered | far wall right end | uniform | active | 10/10 | 10 | +0.0455 | 0.5615 |
| legacy7 | staggered | far wall right end | geometry | stationary | 10/10 | 10 | +0.0043 | 0.6682 |
| legacy7 | staggered | far wall right end | geometry | active | 10/10 | 10 | +0.0321 | 0.5381 |
| legacy7 | staggered | back wall beyond front edge | uniform | stationary | 10/10 | 10 | +0.0247 | 0.6657 |
| legacy7 | staggered | back wall beyond front edge | uniform | active | 10/10 | 10 | -0.0030 | 0.6400 |
| legacy7 | staggered | back wall beyond front edge | geometry | stationary | 10/10 | 10 | +0.0157 | 0.7651 |
| legacy7 | staggered | back wall beyond front edge | geometry | active | 10/10 | 10 | +0.0298 | 0.7336 |

## Scope

Synthetic analytical plant, original noise assumptions, development seeds 100–104. Selection uses surveyed geometry only before simulation; not an online keypoint detector or a field test. No changes to production controller, Android App or firmware. A favorable result would not alone prove that keypoint placement explains the original regression.

## Execution provenance and interpretation

- Benchmark source: [`1ccaed9`](https://github.com/r-b-cheng/embeded_cars/commit/1ccaed9f859045fa77eb852e85fe67e0ab62e278).
- [Successful workflow](https://github.com/r-b-cheng/embeded_cars/actions/runs/48205096212), [comparison artifact (CSV and figures)](https://github.com/r-b-cheng/embeded_cars/actions/runs/48205096212/artifacts/16238341370). This Markdown is copied from the successful comparison job's printed report; no metrics are manually substituted.
- Geometry active improves mean live3 final feature F1 (0.4964 to 0.5629) but only slightly improves global F1 (0.4484 to 0.4567), with a negative stress contrast. The geometry stationary control performs better than geometry active, even though mean accepted supplementary keyframe counts match within schedule. The geometry active schedule averages more extra frames (34.3 vs 29.1) and more extra time (216.0 vs 187.4 seconds) than uniform active. Consequently this measures end-to-end schedule effects, not a pure fixed-budget effect of spatial placement. A time-matched or equal-count cross-schedule follow-up is needed to isolate spatial placement per unit cost. True local returns remain low (62/180 for geometry live3, 60/180 for uniform live3); route completion includes physical human rejoin. Prioritize localization/return diagnostics before altering the controller or claiming a deployment benefit.
