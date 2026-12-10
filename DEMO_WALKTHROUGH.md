# SwarmOS demo and testing walkthrough

Run this walkthrough from the repository root with the Ursina simulator. The full development build opens in **Civilian**. A build containing one profile opens in that profile and shows its available sectors.

## 1. Start a mission and read the HUD

1. Run `python main.py`.
2. Open **Controls** and click **Next sector [Z]** or **Previous sector [X]** until the top banner shows the sector you want. The formation buttons refresh with each sector. **F9** also advances to the next sector.
3. Click a formation in the tables below, then click **Start / Upload [F1]**. This is the arming and mission-start control. The normal phases are **Takeoff → Formation Transit → Autonomous Patrol → Auto RTL → Landed**.
4. Wait for **Autonomous Patrol** before running a test. Open **Controls** and click the test button named in the sector table. Click the same test again to clear it. Selecting a different test also clears the previous one.
5. Let the mission complete or click **Controls → Return home [F5]**. **Controls → Land [L]** commands descent at the current location. Wait for **Landed** before starting another sortie or switching profiles.

| Top-center HUD row | What to look for |
| --- | --- |
| **PROFILE / SECTOR** | The profile and launched sector. **Preview** appears when you browse another sector during a mission. |
| **ACTIVE TEST** | The name of the current scenario. Its test button is highlighted in **Controls**. |
| **FORMATION / PHASE / NAV** | The active formation, phase, progress during patrol or return, and navigation source. |
| **Action** | The live test result, such as aircraft near the moving obstacle or the number of aircraft reporting a synthetic feature. |
| **SWARM AI / EDGE-AI** | A live perception or handoff result, or the current scan state. Per-aircraft events also appear below the aircraft ID in 3D. |

**Coverage [H]** toggles the heatmap display. The map continues recording flight coverage with the display hidden. **Waypoints [6]** shows routes for missions with waypoint tasks. The gold outline previews sector geometry. **P** opens the proof panel. **8** switches between the two perception modes during the mission. **M** opens the legacy manual flight modes.

## 2. Switch between Civilian and Defense

| Direction | Exact action | Expected result |
| --- | --- | --- |
| Civilian → Defense | On the ground, click **Profile: Civilian [9]** or press **9**. | The banner shows **PROFILE: DEFENSE** and **Ready**. The sector list, formation choices, and preview outline refresh. |
| Defense → Civilian | On the ground, click **Profile: Defense [9]** or press **9**. | The banner shows **PROFILE: CIVILIAN** and **Ready**. Your previous Civilian sector and formation selection reappear. |

If a launch or return is in progress, finish landing and press **9** again. Switching clears the active scenario and its temporary markers. Coverage, battery, and ledger history belong to the fleet and carry across the switch. Click **Start / Upload [F1]** to start the selected profile's next mission.

In the Civilian simulator, click **Hybrid: Auto [7]** to try **Offline VIO + Local Mesh** and click it again to restore the automatic preference. The automatic label shows **GPS + Cloud** when both are available or **GPS + Local Mesh** when GPS is available and the cloud path is unavailable. Cyan aircraft navigation lights denote GPS. Amber denotes onboard navigation.

## 3. Civilian sector guide

For each row, select the sector by its HUD title. The table shows exactly which formation buttons are visible and gives one test sequence. Scenario anomaly positions are generated inside the mission footprint. A report appears after an aircraft reaches the feature within sensor range. **Sector anomaly [F8]** cycles through the sector's examples. The cycle is **F8** to plant, **F8** to clear, then **F8** to plant the next example.

| Sector and HUD title | Visible formation buttons | Click sequence and expected result |
| --- | --- | --- |
| **Agriculture** · Precision agriculture scouting | **Lawn-Mower Scan Grid [1]**, **Adaptive Field-Boundary Spread [2]** | **1 → Start / Upload [F1] → Controls → Sector anomaly [F8]**. Aircraft sweep adjacent strips. The first anomaly is a simulated pest patch. Watch for the crop-pest report and heatmap growth. The second example is a dry patch with an NDVI reading. |
| **Building inspection** · Building facade & roof inspection | **3D Parallel Terrain Swath Grid [1]**, **Perimeter Loop Patrol [2]** | **2 → Start / Upload [F1] → Controls → Sector anomaly [F8]**. Aircraft follow the inspection perimeter. A synthetic crack can trigger an inspection and release of unfinished coverage to a peer. |
| **Corporate** · Corporate campus / warehouse audit | **3D Parallel Terrain Swath Grid [1]**, **Perimeter Loop Patrol [2]** | **1 → Start / Upload [F1] → Controls → Sector anomaly [F8]**. Aircraft divide the campus into sweep strips. The first planted example produces an asset-missing report on flyover. |
| **Delivery** · Parcel / medical delivery | **Linear Single-File Convoy [1]**, **Multi-Line Parallel Track Patrol [2]** | **1 → Start / Upload [F1] → Controls → Sector anomaly [F8]**. Aircraft stage in a line before checking the route. The first example is a blocked drop zone. Look for the local depth classification and inspection status. |
| **Government** · Municipal / government area survey | **Dispersed Expanding Search [1]**, **Sequential Follow-the-Leader Trail [2]** | **1 → Start / Upload [F1] → Controls → Moving obstacle [O]**. The expanding formation stages before the assigned survey strips. Aircraft near the orange obstacle steer around it. The action row counts the aircraft in the avoidance area. |
| **Utilities** · Power-line / pipeline patrol (utilities) | **Linear Single-File Convoy [1]**, **Multi-Line Parallel Track Patrol [2]** | **2 → Start / Upload [F1] → Controls → Moving obstacle [O]**. The route preview shows parallel passes. Look for a local LiDAR distance when a drone is within range, followed by continued route coverage. |
| **Mining** · Mining survey & safety monitoring | **3D Parallel Terrain Swath Grid [1]**, **Perimeter Loop Patrol [2]** | **1 → Start / Upload [F1] → Controls → Sector anomaly [F8]**. The first example is a simulated possible gas-leak hotspot. Watch for a thermal inspection, a signed location report, and any coverage handoff. |
| **Site perimeter** · Shipyard / port / site perimeter patrol | **3D Parallel Terrain Swath Grid [1]**, **Perimeter Loop Patrol [2]** | **2 → Start / Upload [F1] → Controls → Sector anomaly [F8] × 3**. The third click plants the second example, an open gate. Aircraft follow segments of the closed loop. Look for **PERIMETER_GATE_OPEN** in the inspection status. |
| **Railway** · Railway autonomous track patrol | **Linear Single-File Convoy [1]**, **Multi-Line Parallel Track Patrol [2]** | **2 → Start / Upload [F1] → Controls → Sector anomaly [F8] × 3**. The third click plants a rail defect. Look for **TRACK_CRACK**, a brief inspection, and the drone ID assigned unfinished coverage when a peer is available. |
| **Search and rescue** · Search & rescue sweep | **Dispersed Expanding Search [1]**, **Sequential Follow-the-Leader Trail [2]** | **1 → Start / Upload [F1] → Controls → Sector anomaly [F8]**. The first example is a simulated survivor. Look for **THERMAL_TARGET**, a brief inspection, and a location report after confirmation. |

For a shared Civilian regression check, run the **Agriculture** mission and open **Controls**. Click **RF jammer [J]** to see the simulator's navigation source and affected-aircraft count change. Turn it off before your next check. Click **Drone failure [K]** with at least two eligible aircraft flying to see a red failed-aircraft marker and task reallocation in the action row. Failure changes the simulated fleet for the rest of that run. Use a fresh app launch if you need the original fleet size.

## 4. Defense sector guide

The following checks exercise the shared simulator flight phases, formation displays, and local site diagnostics. The three Defense formation buttons are **Aerodynamic V-Shape [1]**, **Border Perimeter Linear Patrol [2]**, and **Overwatch Surveillance Grid [3]**. The selected button sets the staging formation. During **Autonomous Patrol**, the sector flies its configured coverage or route.

| Sector and HUD title | Click sequence | Expected result |
| --- | --- | --- |
| **Surveillance** · ISR area reconnaissance | **Aerodynamic V-Shape [1] → Start / Upload [F1] → Controls → Wind / turbulence [5]** | The aircraft stage in a V and move to the survey strips. The cyan gust overlay and action row show the simulation wind input. Watch the aircraft altitude and phase during the check. |
| **Surveillance** · Threat track & contain (non-kinetic) | **Overwatch Surveillance Grid [3] → Start / Upload [F1] → Controls → Moving obstacle [O]** | The aircraft stage in a grid and enter area coverage. Check the orange obstacle, proximity indication, and survey coverage. |
| **Convoy security** · Convoy / asset overwatch | **Aerodynamic V-Shape [1] → Start / Upload [F1] → Controls → Wind / turbulence [5]** | After staging, the aircraft progress along the sector's existing route. Observe the phase, gust overlay, and transition to **Auto RTL** at completion. |
| **Site inspection** · High-risk perimeter inspection | **Border Perimeter Linear Patrol [2] → Start / Upload [F1] → Controls → Sector anomaly [F8]** | The first example is a synthetic site hazard. A flyover shows `DEPTH: SITE_HAZARD` in the local perception text. The third example, **inspection issue**, shows `VISION: SITE_INSPECTION_ISSUE` when detected. |

After any row, turn off the test and wait for **Landed**. Switch profiles and verify that the previous test markers and route overlay disappear, the new sector outline appears, and the persistent heatmap still shows the surveyed cells.
