# NR 5G Slot Simulator

`nr5g_slot_simulator.py` is a slot-by-slot 5G scheduling simulator.

## Features

- Duplex: `FDD`, `TDD`
- TDD pattern input (example: `DDDSU`)
- SCS input: `15/30/60/120 kHz` with automatic slot length
- Simulation duration input (`simulation_time_ms`), default `1000ms`
- DL/UL BW (`20/40/100/200/400 MHz`) configurable independently + SCS based RB mapping
- DL/UL max TBS from MCS table (1/2/3), layers, RB, and overhead
- DL path: `PDCCH -> (k0) -> PDSCH -> (k1) -> PUCCH(ACK/NACK)`
- UL path: `PDCCH -> (k2) -> PUSCH -> decode ACK/NACK`
- UL scheduling modes:
  - `GENIE` (direct UL grant from gNB)
  - `Manual SR` (`ul_scheduling_mode=SR` + `sr_resources.sr_config_mode=MANUAL`)
  - `UL Flow Aligned SR` (`sr_resources.sr_config_mode=ALIGN_UL_FLOW`)
  - `DRX Aligned SR` (`sr_resources.sr_config_mode=ALIGN_DRX`)
  - `Always SR` (SR opportunity on every UL slot, `sr_resources.sr_config_mode=ALWAYS`)
  - `SR` (UE SR on PUCCH -> BSR PUSCH grant -> UL data PUSCH grants)
    - DATA PUSCH carries piggyback BSR (`remaining UL buffer after current PUSCH TB`)
    - last DATA PUSCH reports `BSR=0`, then gNB stops additional UL grants
- UL grant policy: no earlier than `k2`, and grant timing is deferred to be as close to `k2` as possible
- HARQ retransmission with retransmission-first scheduling
- Flow input: `periodicity_us` or `periodicity_fps`, plus `offset_us`, `data_rate_kbps`
- CDRX mode:
  - `NO_CDRX` (always-on PDCCH monitoring)
  - `CDRX` with DRX timers/cycles (including non-integer cycle values like `100over3`)
  - DRX validation against supported 38.331 enum sets
  - DRX active/inactive, DRX timer values, and long/short cycle state shown in timeline/graphic
- Flow profile print at simulation start
- Per-slot text timeline
- Burst latency tracking from traffic arrival to final successful delivery slot-end
  - DL latency end: last successful PDSCH slot-end (does not wait for PUCCH timing)
  - UL latency end: last successful PUSCH slot-end
- End-of-run burst latency stats include `50%-tile`, `90%-tile`, `99%-tile`, `min`, `max` (DL/UL)
- Multi-case Monte-Carlo mode:
  - default `num_cases=1000`
  - per-case flow offsets randomized within each periodicity
  - configurable DL/UL offset relation: `aligned` vs `unaligned`
  - aggregate burst latency and UE power statistics across all cases
  - configurable detailed artifact case range (`detail_case_start..detail_case_end`, default `1..1`)
- Timestamped run output folders under `out/<YYYYMMDD_HHMMSS>/`
  - run conditions/config snapshot recorded in `run_conditions.json`
  - single-case: timeline CSV/graphic + summary text
  - multi-case: aggregate summary text/json + selected case details (`caseXXX`)
- UE power-consumption model:
  - Selectable UE power model/profile by context (`duplex`, `FR`, `Tx/Rx`, UE max BW, operating BW)
  - Separate DL/UL profile sets:
    - DL profile controls `PDCCH`, `PDSCH`, `Sleep`
    - UL profile controls `PUCCH`, `PUSCH` via `tx_power_curve`
  - UL profile matching mode supports:
    - `SPECIFIC_BW`: include BW selectors in UL profile matching
    - `IGNORE_BW`: ignore BW selectors in UL profile matching
  - Active states: `PDCCH only`, `PDCCH+PDSCH`, `PUCCH`, `PUSCH`
  - PUCCH/PUSCH Tx-power-dependent interpolation using RB scaling
  - Configurable UE max Tx power and required dBm at max RB
- Sleep mode:
  - `sleep_mode=GENIE`: CDRX gating is disabled and idle intervals use post-run optimal sleep selection
  - `sleep_mode=CDRX`: CDRX gating/timers are applied from `cdrx` config
  - `sleep_mode=NO_CDRX`: no CDRX and UE continuously monitors PDCCH (always-on monitoring)
  - Candidate states: `DEEP`, `LIGHT`, `MICRO`
  - Transition time/energy considered (`DEEP 20ms/450`, `LIGHT 6ms/100`, `MICRO 0/0` by default)
  - Chooses minimum-energy sleep state per idle interval
- UE average power and energy summary at end of simulation
- End-of-run CDF graphic export (`cdf_summary.png`) for:
  - Burst latency (DL/UL)
  - UE average power
- CSV export
- Graphic timeline PNG export:
  - Time on x-axis
  - Channel rows (PDCCH/PDSCH/PUSCH/PUCCH) as colored slot boxes
  - Sleep row (Deep/Light/Micro/Transition) boxes
  - Duplex slot pattern strip (FDD or TDD `D/S/U`) shown together
  - SR periodic positions marked above slot pattern with `SR` text
  - Input arrows include flow id and burst size (`DL in <flow>:<bits>b`, `UL in <flow>:<bits>b`)
  - Arrows for scheduling/HARQ/retransmission relationships
  - Extra control-causality arrows:
    - `SR(PUCCH) -> UL PDCCH(DCI)`
    - `BSR(PUSCH, non-zero) -> next UL PDCCH(DCI)`
  - Top arrows for DL/UL traffic arrivals
  - Arrival-to-completion latency arrows for each completed burst
  - RETX markers on PDCCH/PDSCH/PUSCH channel rows
  - TB index labels inside PDSCH/PUSCH boxes (retransmissions keep original TB index)
  - Arrival and completion x-position plotted using exact event timestamps on time axis
  - Auto split into multiple images when slot count is large (better visibility)

## Run

```bash
py -3 nr5g_slot_simulator.py --config config_tdd_example.json --max-print-slots 80
```

Note: default is multi-case (`num_cases=1000`).  
For single-case timeline/graphic debugging, add `--num-cases 1`.

FDD example:

```bash
py -3 nr5g_slot_simulator.py --config config_fdd_example.json --max-print-slots 80
```

CSV export:

```bash
py -3 nr5g_slot_simulator.py --config config_tdd_example.json --csv out/timeline.csv
```

Graphic export:

```bash
py -3 nr5g_slot_simulator.py --config config_tdd_example.json --plot out/timeline_graphic.png
```

## Main JSON Inputs

See full commented template: `config_all_params_template.jsonc`
All parameter defaults are explicitly documented there.
Annotated example JSONC files are also available:
- `config_tdd_example.jsonc`
- `config_fdd_example.jsonc`
- `config_tdd_cdrx_align_dl_flow_example.jsonc`

- `duplex_mode`: `"TDD"` or `"FDD"`
- `tdd_pattern`: TDD-only pattern like `"DDDSU"`
- `scs_khz`: `15/30/60/120`
- `bandwidth_mhz`: common fallback BW `20/40/100/200/400` (used when direction-specific BW is not set)
- `dl_bandwidth_mhz`, `ul_bandwidth_mhz`: direction-specific BW `20/40/100/200/400` (optional, default follows `bandwidth_mhz`)
- `simulation_time_ms`: total simulation time in ms (default `1000`)
- `export_cdf_graph`: export CDF summary PNG at end of run (default `true`)
- `num_cases`: number of independent cases (default `1000`)
- `offset_alignment`: `"aligned"` or `"unaligned"` for DL/UL flow offset coupling
- `detail_case_start`, `detail_case_end`: 1-based inclusive case range for detailed logs/graphics in multi-case mode (default `1/1`)
- `num_slots`: optional compatibility field (used only if `simulation_time_ms` is not set)
- `mcs_table`: optional common table id for DL/UL, one of `1/2/3` (default `2`)  
  - `1 = 64QAM Table`, `2 = 256QAM Table`, `3 = Low SE 64QAM Table`
- `dl_mcs_table`, `ul_mcs_table`: table id per direction (`1/2/3`), default `2/2`  
  - `1 = 64QAM Table`, `2 = 256QAM Table`, `3 = Low SE 64QAM Table`
- `dl_mcs`, `ul_mcs`: MCS index (supported range depends on selected table; table1/3 support `0..28`, table2 supports `0..27`)
- `dl_layers`, `ul_layers`: default `4/2`
- `k0`, `k1`, `k2`
- `min_harq_to_dci_retx_slots`, `min_pusch_to_dci_retx_slots`
  - default in `GENIE/NO_CDRX`: `4/4`
  - in `CDRX`, if omitted: auto-set to HARQ-RTT effective slots + 1
    - `min_harq_to_dci_retx_slots = ceil(drx_harq_rtt_timer_dl(symbols)/14) + 1`
    - `min_pusch_to_dci_retx_slots = ceil(drx_harq_rtt_timer_ul(symbols)/14) + 1`
  - if both min_* and DRX HARQ-RTT are set in CDRX and differ, warning is printed
  - retransmission DCI scheduling always uses min_* values
- `ul_scheduling_mode`: `"GENIE"` or `"SR"` (default `"GENIE"`)
- `sr_resources`: SR config block.
  - `sr_config_mode`: `"MANUAL"`, `"ALIGN_UL_FLOW"`, `"ALIGN_DRX"`, `"ALWAYS"` (default `"MANUAL"`)
  - `align_flow_id`: optional UL flow id or id-list for `ALIGN_UL_FLOW` (for example `"ul_camera"` or `["ul_camera","ul_sensor"]`); if omitted, first UL flow is used
  - `resources`: manual SR resource list (used in `MANUAL` mode), each item: `id`, `periodicity_us` (or `periodicity_ms`), `offset_us`
  - 38.331 SR slot periodicity set: `sl1/sl2/sl4/sl5/sl8/sl10/sl16/sl20/sl40/sl80/sl160/sl320/sl640/sl1280/sl2560/sl5120`
  - if SR mode MANUAL and no resources are provided, default is `sl10` periodic (`10 * slot_length_us`) with offset at first UL slot
  - in `ALIGN_UL_FLOW`, SR is auto-aligned from selected UL flow periodicity/offset
  - in `ALIGN_DRX`, SR opportunities are aligned to DRX on-duration starts and mapped to first UL slot
  - non-standard SR periodicity/offset (including auto-derived) is warned in output
- `cdrx`: optional CDRX config block
  - effective when `sleep_mode="CDRX"` (in `GENIE`/`NO_CDRX`, simulator forces CDRX off)
  - `cdrx_config_mode`: `"MANUAL"` or `"ALIGN_DL_FLOW"`
  - `drx_on_duration_timer`: supports sub-ms `1..31` (1/32ms) and ms enum `1,2,3,4,5,6,8,10,20,30,40,50,60,80,100,200,300,400,500,600,800,1000,1200,1600`
  - `drx_inactivity_timer` allowed ms enum: `0,1,2,3,4,5,6,8,10,20,30,40,50,60,80,100,200,300,500,750,1280,1920,2560`
  - `drx_harq_rtt_timer_dl/ul`: symbol count `0..448` (38.331 symbol-domain)
    - simulator internally maps to slots as `ceil(symbol/14)`
    - legacy `harq_rtt_dl_slots/harq_rtt_ul_slots` is accepted (deprecated; converted as `slots*14`)
  - `drx_retransmission_timer_dl/ul` allowed `slX`: `0,1,2,4,6,8,16,24,33,40,64,80,96,112,128,160,320`
  - `drx_start_offset`: `>=0` and `< drx_long_cycle` (out-of-range is normalized by modulo)
  - `drx_slot_offset`: `0..31` ticks (`1/32ms`); alternative `drx_slot_offset_ms` supports `[0,1)ms` with `1/32ms` alignment
  - `drx_short_cycle_timer`: `1..16` (used only when short cycle is enabled)
  - `drx_long_cycle` allowed integer ms: `10,20,32,40,60,64,70,80,128,160,256,320,512,640,1024,1280,2048,2560,5120,10240`
  - `drx_long_cycle` allowed non-integer ms: `1001/240,25/6,25/3,1001/120,100/9,25/2,40/3,125/9,50/3,1001/60,125/6,200/9,250/9,100/3,1001/30,75/2,125/3,1001/24,200/3,1001/15,250/3,1001/12,400/3`
  - `drx_short_cycle` allowed integer ms: `2,3,4,5,6,7,8,10,14,16,20,30,32,35,40,64,80,128,160,256,320,512,640`
  - `drx_short_cycle` allowed non-integer ms: `1001/240,25/6,25/3,1001/120,100/9,25/2,40/3,125/9,50/3,1001/60,125/6,200/9,100/3,1001/30,125/3,1001/24,200/3`
  - constraint: `drx_long_cycle` must be integer multiple of `drx_short_cycle` (otherwise shortDRX is disabled)
  - non-integer cycles can be entered as tokens like `100over3`
  - non-standard/out-of-range DRX values (including auto-derived) are warned, and nearest supported value is used
- `dl_nack_prob`, `ul_nack_prob`
- `overhead_ratio`
- `sleep_mode`: `"GENIE"`, `"CDRX"`, or `"NO_CDRX"` (default `"GENIE"`)
- `ue_max_tx_power_dbm`: default `23`
- `pusch_tx_required_dbm_at_max_rb`: default `21`
- `pucch_tx_required_dbm_at_max_rb`: default `21`
- `ue_power_model`: UE power profile selection/config block
  - `model`: model name (built-in default: `3GPP_6GR`)
  - `fr`: `FR1`/`FR2`/`FR3` for profile matching
  - `ue_max_dl_bandwidth_mhz`, `ue_max_ul_bandwidth_mhz`: UE capability BW for profile matching
  - `tx`, `rx`: profile matching counts; if omitted, simulator uses `ul_layers` as Tx and `dl_layers` as Rx
  - profile lists:
    - `dl_profiles`: DL-only profile list (`PDCCH/PDSCH/Sleep` power)
    - `ul_profiles`: UL-only profile list (`tx_power_curve`)
    - `profiles`: legacy common profile list (applies to both when matched)
  - `ul_profile_match_mode`: `IGNORE_BW` (default) or `SPECIFIC_BW`
    - `IGNORE_BW`: UL profile matching ignores UE-max/operating BW selectors
    - `SPECIFIC_BW`: UL profile matching uses BW selectors too
  - each profile supports selectors:
    - `duplex_mode`, `fr`, `tx`, `rx`
    - `ue_max_dl_bandwidth_mhz`, `ue_max_ul_bandwidth_mhz`
    - `operating_dl_bandwidth_mhz`, `operating_ul_bandwidth_mhz`
  - power payload fields:
    - DL profile: `pdcch_only`, `pdcch_pdsch`, `pdsch_only`, `sleep_power`, `sleep_transition`
    - UL profile: `tx_power_curve`
  - power numeric fields accept either number or arithmetic-expression string (for example `100*3.2`, `45*(1.6+0.3)`)
  - inline power overrides:
    - legacy top-level: `pdcch_only`, `pdcch_pdsch`, `pdsch_only`, `sleep_power`, `sleep_transition`, `tx_power_curve`
    - directional: `dl_power={...}`, `ul_power={tx_power_curve:[...]}`
  - built-in DL profiles (all `FR1`, `Rx=4`):
    - `ue_max_dl_bandwidth_mhz=100` and `operating_dl_bandwidth_mhz=100`
    - `ue_max_dl_bandwidth_mhz=200` and `operating_dl_bandwidth_mhz=200`
    - `ue_max_dl_bandwidth_mhz=400` and `operating_dl_bandwidth_mhz=400`
  - 100MHz DL profile:
    - `pdcch_only="100*1"`
    - `pdcch_pdsch="300*1"` (`pdsch_only` same)
    - sleep power: `DEEP="1"`, `LIGHT="20*1"`, `MICRO="45*1"`
  - 200MHz DL profile:
    - `pdcch_only="100*3.2"`
    - `pdcch_pdsch="300*4.6"` (`pdsch_only` same)
    - sleep power: `DEEP="1"`, `LIGHT="20*1"`, `MICRO="45*(1.6+0.3)"`
  - 400MHz DL profile:
    - `pdcch_only="100*3.2"`
    - `pdcch_pdsch="300*4.6"` (`pdsch_only` same)
    - sleep power: `DEEP="1"`, `LIGHT="20*1"`, `MICRO="45*3.2"`
  - all three DL profiles include same sleep transition:
    - `DEEP={time_ms:20.0, energy:450.0}`
    - `LIGHT={time_ms:6.0, energy:100.0}`
    - `MICRO={time_ms:0.0, energy:0.0}`
  - built-in UL curve (`3GPP_6GR`):
    - selector uses user input `fr` (not hardcoded `FR1`)
    - when `ul_profile_match_mode=IGNORE_BW`, BW selector is ignored
    - note: below curve values are FR1 reference values
    - `tx=2` curve:
      - `{dbm:0.0, power:"250.0 * 1.4"}`
      - `{dbm:10.0, power:"340.0 * 1.4"}`
      - `{dbm:15.0, power:"410.0 * 1.4"}`
      - `{dbm:20.0, power:"560.0 * 1.4"}`
      - `{dbm:23.0, power:"700.0 * 1.4"}`
      - `{dbm:26.0, power:"1100.0 * 1.4"}`
    - `tx=1` curve:
      - `{dbm:0.0, power:"250.0 * 1.0"}`
      - `{dbm:10.0, power:"340.0 * 1.0"}`
      - `{dbm:15.0, power:"410.0 * 1.0"}`
      - `{dbm:20.0, power:"560.0 * 1.0"}`
      - `{dbm:23.0, power:"700.0 * 1.0"}`
      - `{dbm:26.0, power:"1100.0 * 1.0"}`
- `debug_power`: if `true`, print detailed PUSCH/PUCCH power calculation lines in text timeline
- `debug_graphic`: optional graphic overlay toggles
  - `show_bsr`: show BSR value labels on PUSCH boxes
  - `show_tbs`: show actual per-slot transmitted `TBS=<bits>` on PDSCH/PUSCH boxes
  - `show_arrival_detail`: show flow+size labels at DL/UL input arrows
  - `show_axis_max_tbs`: show small `Max TBS = ...b` text under PDSCH/PUSCH labels on left axis
  - `show_drx_timers`: show DRX timer overlays in graphic
- `dl_flows`, `ul_flows`
  - per flow periodicity can be set with `periodicity_us` or `periodicity_fps` (exact fractional timing supported)

## CLI Options

- `--max-print-slots N`: print first N slots in text timeline
- `--sim-time-ms N`: override simulation duration in ms
- `--ul-scheduling-mode MODE`: choose UL scheduling mode (`GENIE`, `SR`)
- `--sr-config-mode MODE`: SR mode detail (`MANUAL`, `ALIGN_UL_FLOW`, `ALIGN_DRX`, `ALWAYS`) and writes into `sr_resources.sr_config_mode`
- `--mcs-table 1|2|3`: set common DL/UL MCS table (`1=64QAM`, `2=256QAM`, `3=Low SE 64QAM`)
- `--dl-mcs-table 1|2|3`: set DL MCS table (`1=64QAM`, `2=256QAM`, `3=Low SE 64QAM`)
- `--ul-mcs-table 1|2|3`: set UL MCS table (`1=64QAM`, `2=256QAM`, `3=Low SE 64QAM`)
- `--num-cases N`: override number of cases
- `--offset-alignment aligned|unaligned`: choose DL/UL offset coupling mode
- `--detail-case-start N`: first case index for detailed artifacts (multi-case mode)
- `--detail-case-end N`: last case index for detailed artifacts (multi-case mode)
- `--csv PATH`: export timeline CSV
- `--plot PATH`: optional extra graphic export path (run-specific graphic is always saved under timestamped `out/...` folder)
- `--plot-slots N`: render first N slots in graphic
- `--plot-slots-per-figure N`: max slots per image before splitting (default from config or `80`)
- `--no-plot`: disable graphic export
- `--cdf PATH`: optional extra export path for CDF summary graphic
- `--no-cdf`: disable CDF summary graphic export
- `--debug-power`: print per-slot PUSCH/PUCCH power calculation details (RB -> dBm -> interpolation)

When `num_cases > 1`, aggregate mode runs and exports detailed artifacts for the selected range under `out/<run_ts>/caseXXX/`.

## Simplifications

- At most one PDSCH and one PUSCH allocation per slot
- TDD `S` slot UL symbols are intentionally not modeled for data
- HARQ process id / codeblock details are simplified
- Unsupported BW/SCS combinations are rejected
#   6 G  
 