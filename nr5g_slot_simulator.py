#!/usr/bin/env python3
"""
NR 5G slot-based simulator (simplified but behavior-focused).

Features:
- FDD / TDD (pattern like DDDSU)
- Slot-by-slot scheduling
- PDCCH / PDSCH / PUCCH / PUSCH procedure
- HARQ ACK/NACK with retransmission priority
- MCS-based spectral efficiency and per-slot max TBS
- Flow input with periodicity/offset/data rate
- Per-slot visual text timeline + optional CSV export
"""

from __future__ import annotations

import argparse
import ast
from bisect import bisect_left
from collections import deque
import copy
import csv
from datetime import datetime
from fractions import Fraction
import json
import math
import os
import random
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

if "MPLCONFIGDIR" not in os.environ:
    _mpl_cfg_dir = Path(__file__).resolve().parent / ".mplconfig"
    _mpl_cfg_dir.mkdir(parents=True, exist_ok=True)
    os.environ["MPLCONFIGDIR"] = str(_mpl_cfg_dir)

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle
except Exception:
    plt = None
    Line2D = None
    Rectangle = None


RE_PER_RB = 14 * 12
SYMBOLS_PER_SLOT = 14

SLOT_LENGTH_MS_BY_SCS = {
    15: 1.0,
    30: 0.5,
    60: 0.25,
    120: 0.125,
}

MU_BY_SCS = {
    15: 0,
    30: 1,
    60: 2,
    120: 3,
}

# 38.214 Table 5.3-1 / 5.3-2 (simplified for this simulator).
# N1 is PDSCH decoding time in symbols.
PDSCH_N1_CAP1_POS0 = {
    0: Fraction(8, 1),
    1: Fraction(10, 1),
    2: Fraction(17, 1),
    3: Fraction(20, 1),
}
PDSCH_N1_CAP1_NON_POS0 = {
    0: Fraction(13, 1),
    1: Fraction(13, 1),
    2: Fraction(20, 1),
    3: Fraction(24, 1),
}
PDSCH_N1_CAP2 = {
    0: Fraction(3, 1),
    1: Fraction(9, 2),
    2: Fraction(9, 1),  # FR1 case in table 5.3-2
}

# 3GPP-like RB table subset (common combinations for this simulator)
# Key: (bandwidth_mhz, scs_khz)
RB_TABLE = {
    (20, 15): 106,
    (20, 30): 51,
    (20, 60): 24,
    (40, 15): 216,
    (40, 30): 106,
    (40, 60): 51,
    (100, 30): 273,
    (100, 60): 135,
    (100, 120): 66,
    (200, 30): 546,
    (200, 60): 270,
    (200, 120): 132,
    # Extended DL-capable bandwidth support.
    (400, 30): 1092,
    (400, 60): 540,
    (400, 120): 264,
}

# 3GPP MCS table 1 spectral efficiency (64QAM, indices 0..28)
SPECTRAL_EFF_TABLE_1 = {
    0: 0.2344,
    1: 0.3066,
    2: 0.3770,
    3: 0.4902,
    4: 0.6016,
    5: 0.7402,
    6: 0.8770,
    7: 1.0273,
    8: 1.1758,
    9: 1.3262,
    10: 1.3281,
    11: 1.4766,
    12: 1.6953,
    13: 1.9141,
    14: 2.1602,
    15: 2.4063,
    16: 2.5703,
    17: 2.5664,
    18: 2.7305,
    19: 3.0293,
    20: 3.3223,
    21: 3.6094,
    22: 3.9023,
    23: 4.2129,
    24: 4.5234,
    25: 4.8164,
    26: 5.1152,
    27: 5.3320,
    28: 5.5547,
}

# 3GPP MCS table 2 spectral efficiency (256QAM, indices 0..27)
SPECTRAL_EFF_TABLE_2 = {
    0: 0.2344,
    1: 0.3770,
    2: 0.6016,
    3: 0.8770,
    4: 1.1758,
    5: 1.4766,
    6: 1.6953,
    7: 1.9141,
    8: 2.1602,
    9: 2.4063,
    10: 2.5703,
    11: 2.7305,
    12: 3.0293,
    13: 3.3223,
    14: 3.6094,
    15: 3.9023,
    16: 4.2129,
    17: 4.5234,
    18: 4.8164,
    19: 5.1152,
    20: 5.3320,
    21: 5.5547,
    22: 5.8906,
    23: 6.2266,
    24: 6.5703,
    25: 6.9141,
    26: 7.1602,
    27: 7.4063,
}

# 3GPP MCS table 3 spectral efficiency (Low SE 64QAM, indices 0..28)
SPECTRAL_EFF_TABLE_3 = {
    0: 0.0586,
    1: 0.0781,
    2: 0.0977,
    3: 0.1250,
    4: 0.1523,
    5: 0.1934,
    6: 0.2344,
    7: 0.3066,
    8: 0.3770,
    9: 0.4902,
    10: 0.6016,
    11: 0.7402,
    12: 0.8770,
    13: 1.0273,
    14: 1.1758,
    15: 1.3281,
    16: 1.4766,
    17: 1.6953,
    18: 1.9141,
    19: 2.1602,
    20: 2.4063,
    21: 2.5664,
    22: 2.7305,
    23: 3.0293,
    24: 3.3223,
    25: 3.6094,
    26: 3.9023,
    27: 4.2129,
    28: 4.5234,
}

MCS_SPECTRAL_EFF_TABLES = {
    1: SPECTRAL_EFF_TABLE_1,
    2: SPECTRAL_EFF_TABLE_2,
    3: SPECTRAL_EFF_TABLE_3,
}

# DRX enums from 38.331 (subset used in this simulator)
DRX_ON_DURATION_MS_ENUM = {
    1,
    2,
    3,
    4,
    5,
    6,
    8,
    10,
    20,
    30,
    40,
    50,
    60,
    80,
    100,
    200,
    300,
    400,
    500,
    600,
    800,
    1000,
    1200,
    1600,
}

DRX_INACTIVITY_MS_ENUM = {
    0,
    1,
    2,
    3,
    4,
    5,
    6,
    8,
    10,
    20,
    30,
    40,
    50,
    60,
    80,
    100,
    200,
    300,
    500,
    750,
    1280,
    1920,
    2560,
}

DRX_RETX_SLOT_ENUM = {
    0,
    1,
    2,
    4,
    6,
    8,
    16,
    24,
    33,
    40,
    64,
    80,
    96,
    112,
    128,
    160,
    320,
}

DRX_LONG_CYCLE_MS_ENUM = {
    Fraction(10, 1),
    Fraction(20, 1),
    Fraction(32, 1),
    Fraction(40, 1),
    Fraction(60, 1),
    Fraction(64, 1),
    Fraction(70, 1),
    Fraction(80, 1),
    Fraction(128, 1),
    Fraction(160, 1),
    Fraction(256, 1),
    Fraction(320, 1),
    Fraction(512, 1),
    Fraction(640, 1),
    Fraction(1024, 1),
    Fraction(1280, 1),
    Fraction(2048, 1),
    Fraction(2560, 1),
    Fraction(5120, 1),
    Fraction(10240, 1),
    # r18 non-integer long cycles
    Fraction(1001, 240),
    Fraction(25, 6),
    Fraction(25, 3),
    Fraction(1001, 120),
    Fraction(100, 9),
    Fraction(25, 2),
    Fraction(40, 3),
    Fraction(125, 9),
    Fraction(50, 3),
    Fraction(1001, 60),
    Fraction(125, 6),
    Fraction(200, 9),
    Fraction(250, 9),
    Fraction(100, 3),
    Fraction(1001, 30),
    Fraction(75, 2),
    Fraction(125, 3),
    Fraction(1001, 24),
    Fraction(200, 3),
    Fraction(1001, 15),
    Fraction(250, 3),
    Fraction(1001, 12),
    Fraction(400, 3),
}

DRX_SHORT_CYCLE_MS_ENUM = {
    Fraction(2, 1),
    Fraction(3, 1),
    Fraction(4, 1),
    Fraction(5, 1),
    Fraction(6, 1),
    Fraction(7, 1),
    Fraction(8, 1),
    Fraction(10, 1),
    Fraction(14, 1),
    Fraction(16, 1),
    Fraction(20, 1),
    Fraction(30, 1),
    Fraction(32, 1),
    Fraction(35, 1),
    Fraction(40, 1),
    Fraction(64, 1),
    Fraction(80, 1),
    Fraction(128, 1),
    Fraction(160, 1),
    Fraction(256, 1),
    Fraction(320, 1),
    Fraction(512, 1),
    Fraction(640, 1),
    # r18 non-integer short cycles
    Fraction(1001, 240),
    Fraction(25, 6),
    Fraction(25, 3),
    Fraction(1001, 120),
    Fraction(100, 9),
    Fraction(25, 2),
    Fraction(40, 3),
    Fraction(125, 9),
    Fraction(50, 3),
    Fraction(1001, 60),
    Fraction(125, 6),
    Fraction(200, 9),
    Fraction(100, 3),
    Fraction(1001, 30),
    Fraction(125, 3),
    Fraction(1001, 24),
    Fraction(200, 3),
}

SR_PERIODICITY_SLOT_ENUM = {
    1,
    2,
    4,
    5,
    8,
    10,
    16,
    20,
    40,
    80,
    160,
    320,
    640,
    1280,
    2560,
    5120,
}

MEAS_GAP_MGL_MS_ENUM = {
    Fraction(1, 1),
    Fraction(3, 2),
    Fraction(2, 1),
    Fraction(3, 1),
    Fraction(7, 2),
    Fraction(4, 1),
    Fraction(5, 1),
    Fraction(11, 2),
    Fraction(6, 1),
    Fraction(10, 1),
    Fraction(20, 1),
}

MEAS_GAP_MGRP_MS_ENUM = {
    Fraction(20, 1),
    Fraction(40, 1),
    Fraction(80, 1),
    Fraction(160, 1),
}

MEAS_GAP_MGTA_MS_ENUM = {
    Fraction(0, 1),
    Fraction(1, 4),
    Fraction(1, 2),
    Fraction(3, 4),
}

MEAS_GAP_MGL_CANON: Dict[Fraction, str] = {
    Fraction(1, 1): "ms1",
    Fraction(3, 2): "ms1dot5",
    Fraction(2, 1): "ms2",
    Fraction(3, 1): "ms3",
    Fraction(7, 2): "ms3dot5",
    Fraction(4, 1): "ms4",
    Fraction(5, 1): "ms5",
    Fraction(11, 2): "ms5dot5",
    Fraction(6, 1): "ms6",
    Fraction(10, 1): "ms10",
    Fraction(20, 1): "ms20",
}


@dataclass
class Flow:
    flow_id: str
    periodicity_us_num: int
    data_rate_kbps: float
    periodicity_us_den: int = 1
    offset_us: int = 0
    next_arrival_us: int = field(init=False)
    _accum_num: int = field(init=False, default=0)
    periodicity_src: str = "periodicity_us"

    def __post_init__(self) -> None:
        self.next_arrival_us = self.offset_us

    @property
    def periodicity_us(self) -> float:
        return float(self.periodicity_us_num) / float(max(1, self.periodicity_us_den))

    def bits_per_arrival(self) -> int:
        # kbps * period(us) / 1000 = bits
        bits = self.data_rate_kbps * self.periodicity_us / 1000.0
        return max(1, int(round(bits)))

    def advance_next_arrival(self) -> None:
        den = max(1, int(self.periodicity_us_den))
        num = max(1, int(self.periodicity_us_num))
        base = num // den
        rem = num % den
        self.next_arrival_us += base
        self._accum_num += rem
        if self._accum_num >= den:
            carry = self._accum_num // den
            self.next_arrival_us += carry
            self._accum_num -= carry * den


@dataclass
class HarqPacket:
    packet_id: int
    direction: str  # DL or UL
    bits: int
    flow_id: str
    harq_unit_id: Optional[int] = None
    harq_proc_id: Optional[int] = None
    ul_msg_type: str = "DATA"  # DATA or BSR
    bsr_report_bits: int = 0
    attempt: int = 1
    first_tx_slot: Optional[int] = None
    last_tx_slot: Optional[int] = None
    last_grant_slot: Optional[int] = None
    ready_slot: int = 0
    last_dl_nack_slot: Optional[int] = None
    last_ul_nack_slot: Optional[int] = None
    chunks: List[Tuple[int, int]] = field(default_factory=list)  # (burst_id, bits)
    burst_id: Optional[int] = None
    tb_index: Optional[int] = None
    dl_msg_type: str = "DATA"  # DATA or DRX_MAC_CE_ONLY
    drx_mac_ce_type: Optional[str] = None  # DRX_COMMAND or LONG_DRX_COMMAND


@dataclass
class Burst:
    burst_id: int
    burst_no: int
    flow_burst_no: int
    direction: str  # DL or UL
    flow_id: str
    arrival_time_us: int
    arrival_slot: int
    bits_total: int
    bits_assigned: int = 0
    bits_delivered: int = 0
    bits_dropped: int = 0
    last_success_slot: Optional[int] = None
    completion_slot: Optional[int] = None
    completion_time_us: Optional[int] = None


@dataclass
class BurstLatencyRecord:
    burst_id: int
    direction: str
    flow_id: str
    arrival_time_us: int
    completion_time_us: int
    latency_us: int
    arrival_slot: int
    completion_slot: int


@dataclass
class SRResource:
    sr_id: str
    periodicity_us_num: int
    offset_us: int
    periodicity_us_den: int = 1


@dataclass
class MeasurementGapConfig:
    mg_id: str
    gap_offset_slots: int
    mgl_ms: Fraction
    mgrp_ms: Fraction
    mgta_ms: Fraction
    mgl_token: str


@dataclass
class MeasurementGapEvent:
    mg_id: str
    start_us: Fraction
    end_us: Fraction
    mgl_token: str


@dataclass
class CDRXConfig:
    mode: str  # NO_CDRX or CDRX
    config_mode: str  # MANUAL or ALIGN_DL_FLOW
    on_duration_ms: Fraction
    inactivity_ms: Fraction
    harq_rtt_dl_symbols: int
    harq_rtt_ul_symbols: int
    harq_rtt_dl_slots: int
    harq_rtt_ul_slots: int
    retrans_dl_slots: int
    retrans_ul_slots: int
    long_cycle_ms: Fraction
    start_offset_ms: Fraction
    slot_offset_ms: Fraction
    short_cycle_ms: Optional[Fraction] = None
    short_cycle_timer: int = 0
    align_flow_id: Optional[str] = None


@dataclass
class SlotLog:
    slot: int
    time_ms: float
    slot_type: str
    arrival_dl_bits: int = 0
    arrival_ul_bits: int = 0
    arrival_dl_flows: List[str] = field(default_factory=list)
    arrival_ul_flows: List[str] = field(default_factory=list)
    mg_active: bool = False
    mg_ids: List[str] = field(default_factory=list)
    pdcch_monitor: bool = False
    pdcch_events: List[str] = field(default_factory=list)
    pdsch_event: Optional[str] = None
    pusch_event: Optional[str] = None
    pdsch_tb_index: Optional[int] = None
    pusch_tb_index: Optional[int] = None
    pdsch_mac_ce: Optional[str] = None
    pdsch_bits: int = 0
    pdsch_tbs_bits: int = 0
    pusch_bits: int = 0
    pusch_tbs_bits: int = 0
    pusch_bsr_bits: Optional[int] = None
    pusch_is_bsr_only: bool = False
    ue_active_state: str = "IDLE"
    ue_active_power: float = 0.0
    ue_tx_power_dbm: Optional[float] = None
    ue_tx_rb: Optional[int] = None
    ue_sleep_state: str = "ACTIVE"
    ue_power: float = 0.0
    ue_power_debug: str = ""
    drx_active: bool = False
    drx_cycle_mode: str = "NO_CDRX"
    drx_on_remain: int = 0
    drx_inact_remain: int = 0
    drx_rtt_dl_remain: int = 0
    drx_rtt_ul_remain: int = 0
    drx_retx_dl_remain: int = 0
    drx_retx_ul_remain: int = 0
    drx_rtt_dl_by_hid: Dict[int, int] = field(default_factory=dict)
    drx_retx_dl_by_hid: Dict[int, int] = field(default_factory=dict)
    drx_rtt_ul_by_hid: Dict[int, int] = field(default_factory=dict)
    drx_retx_ul_by_hid: Dict[int, int] = field(default_factory=dict)
    pucch_events: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)


@dataclass
class VisualLink:
    src_slot: int
    dst_slot: int
    src_track: str
    dst_track: str
    kind: str
    packet_id: int
    is_retx: bool = False
    src_time_us: Optional[int] = None
    dst_time_us: Optional[int] = None


@dataclass
class DlHarqFeedback:
    packet: HarqPacket
    nack: bool


class SimulatorError(Exception):
    pass


class NR5GSlotSimulator:
    def __init__(self, cfg: Dict) -> None:
        self.cfg = cfg
        self.config_warnings: List[str] = []
        self.duplex_mode = str(cfg.get("duplex_mode", "TDD")).upper()
        if self.duplex_mode not in {"TDD", "FDD"}:
            raise SimulatorError("duplex_mode must be TDD or FDD")

        self.tdd_pattern = str(cfg.get("tdd_pattern", "DDDSU")).upper()
        if self.duplex_mode == "TDD":
            if not self.tdd_pattern:
                raise SimulatorError("tdd_pattern is required for TDD")
            if any(ch not in {"D", "S", "U"} for ch in self.tdd_pattern):
                raise SimulatorError("tdd_pattern supports only D/S/U")

        self.scs_khz = int(cfg.get("scs_khz", 30))
        if self.scs_khz not in SLOT_LENGTH_MS_BY_SCS:
            raise SimulatorError("scs_khz must be one of 15/30/60/120")

        self.slot_length_ms = SLOT_LENGTH_MS_BY_SCS[self.scs_khz]
        self.slot_length_us = int(round(self.slot_length_ms * 1000.0))

        common_bw = int(cfg.get("bandwidth_mhz", 100))
        self.dl_bandwidth_mhz = int(cfg.get("dl_bandwidth_mhz", common_bw))
        self.ul_bandwidth_mhz = int(cfg.get("ul_bandwidth_mhz", common_bw))
        self.bandwidth_mhz = common_bw  # compatibility field

        dl_rb_key = (self.dl_bandwidth_mhz, self.scs_khz)
        ul_rb_key = (self.ul_bandwidth_mhz, self.scs_khz)
        if dl_rb_key not in RB_TABLE:
            raise SimulatorError(
                f"Unsupported DL BW/SCS combination for RB table: {dl_rb_key}. "
                "Try one of supported keys in RB_TABLE."
            )
        if ul_rb_key not in RB_TABLE:
            raise SimulatorError(
                f"Unsupported UL BW/SCS combination for RB table: {ul_rb_key}. "
                "Try one of supported keys in RB_TABLE."
            )
        self.dl_rb_count_bw = RB_TABLE[dl_rb_key]
        self.ul_rb_count_bw = RB_TABLE[ul_rb_key]

        dl_rb_limit_new = cfg.get("dl_max_rb", None)
        ul_rb_limit_new = cfg.get("ul_max_rb", None)
        dl_rb_limit_old = cfg.get("dl_rb_limit", None)
        ul_rb_limit_old = cfg.get("ul_rb_limit", None)
        if dl_rb_limit_new is None and dl_rb_limit_old is not None:
            self._warn_config("dl_rb_limit is deprecated; use dl_max_rb.")
        if ul_rb_limit_new is None and ul_rb_limit_old is not None:
            self._warn_config("ul_rb_limit is deprecated; use ul_max_rb.")
        if dl_rb_limit_new is not None and dl_rb_limit_old is not None:
            self._warn_config("Both dl_max_rb and dl_rb_limit are set; using dl_max_rb.")
        if ul_rb_limit_new is not None and ul_rb_limit_old is not None:
            self._warn_config("Both ul_max_rb and ul_rb_limit are set; using ul_max_rb.")

        dl_rb_limit_raw = dl_rb_limit_new if dl_rb_limit_new is not None else dl_rb_limit_old
        ul_rb_limit_raw = ul_rb_limit_new if ul_rb_limit_new is not None else ul_rb_limit_old
        self.dl_max_rb_cfg = self._parse_rb_limit(
            dl_rb_limit_raw, "dl_max_rb", self.dl_rb_count_bw
        )
        self.ul_max_rb_cfg = self._parse_rb_limit(
            ul_rb_limit_raw, "ul_max_rb", self.ul_rb_count_bw
        )

        self.dl_rb_count = (
            int(self.dl_max_rb_cfg) if self.dl_max_rb_cfg is not None else int(self.dl_rb_count_bw)
        )
        self.ul_rb_count = (
            int(self.ul_max_rb_cfg) if self.ul_max_rb_cfg is not None else int(self.ul_rb_count_bw)
        )
        self.rb_count = self.dl_rb_count  # compatibility field

        sim_time_ms_cfg = cfg.get("simulation_time_ms", None)
        if sim_time_ms_cfg is not None:
            requested = float(sim_time_ms_cfg)
            if requested <= 0.0:
                raise SimulatorError("simulation_time_ms must be > 0")
            self.requested_simulation_time_ms = requested
            self.num_slots = int(math.ceil(requested / self.slot_length_ms))
        else:
            default_slots = int(math.ceil(1000.0 / self.slot_length_ms))
            self.num_slots = int(cfg.get("num_slots", default_slots))
            self.requested_simulation_time_ms = self.num_slots * self.slot_length_ms
        if self.num_slots <= 0:
            raise SimulatorError("num_slots must be > 0")
        self.simulation_time_ms = self.num_slots * self.slot_length_ms

        self.seed = int(cfg.get("seed", 1))
        self.rng = random.Random(self.seed)

        self.k0 = int(cfg.get("k0", 0))
        self.k1 = int(cfg.get("k1", 2))
        self.k2 = int(cfg.get("k2", 2))
        dl_retx_new = cfg.get("min_harq_to_dci_retx_slots", None)
        ul_retx_new = cfg.get("min_pusch_to_dci_retx_slots", None)
        dl_retx_old = cfg.get("dl_min_retx", None)
        ul_retx_old = cfg.get("ul_min_retx", None)
        if dl_retx_new is None and dl_retx_old is not None:
            self._warn_config(
                "dl_min_retx is deprecated; use min_harq_to_dci_retx_slots."
            )
        if ul_retx_new is None and ul_retx_old is not None:
            self._warn_config(
                "ul_min_retx is deprecated; use min_pusch_to_dci_retx_slots."
            )
        if dl_retx_new is not None and dl_retx_old is not None:
            self._warn_config(
                "Both min_harq_to_dci_retx_slots and dl_min_retx are set; using min_harq_to_dci_retx_slots."
            )
        if ul_retx_new is not None and ul_retx_old is not None:
            self._warn_config(
                "Both min_pusch_to_dci_retx_slots and ul_min_retx are set; using min_pusch_to_dci_retx_slots."
            )
        self._cfg_min_harq_to_dci_retx_slots = (
            int(dl_retx_new) if dl_retx_new is not None else (
                int(dl_retx_old) if dl_retx_old is not None else None
            )
        )
        self._cfg_min_pusch_to_dci_retx_slots = (
            int(ul_retx_new) if ul_retx_new is not None else (
                int(ul_retx_old) if ul_retx_old is not None else None
            )
        )
        self.min_sr_to_ul_grant_slots = int(cfg.get("min_sr_to_ul_grant_slots", 2))
        self.min_data_to_dci_us = int(cfg.get("min_data_to_dci_us", 0))
        self.min_data_to_sr_us = int(cfg.get("min_data_to_sr_us", 0))
        self.pusch_decode_processing_us = int(cfg.get("pusch_decode_processing_us", 500))
        (
            self.pdsch_processing_capability,
            self.pdsch_mapping_type,
            self.pdsch_dmrs_additional_position,
            self.pdsch_processing_n1_symbols,
            self.pdsch_decode_processing_us,
        ) = self._build_pdsch_processing_profile(cfg)
        if "pdsch_decode_processing_us" in cfg:
            self._warn_config(
                "pdsch_decode_processing_us is deprecated; "
                "using table-based PDSCH processing model "
                "(pdsch_processing_capability/downlink_mapping_type/dmrs_additional_position)."
            )
        if min(self.k0, self.k1, self.k2) < 0:
            raise SimulatorError("k0/k1/k2 must be >= 0")
        if min(
            self.min_sr_to_ul_grant_slots,
            self.min_data_to_dci_us,
            self.min_data_to_sr_us,
            self.pusch_decode_processing_us,
        ) < 0:
            raise SimulatorError(
                "min_sr_to_ul_grant_slots/min_data_to_dci_us/min_data_to_sr_us/"
                "pusch_decode_processing_us must be >= 0"
            )

        self.dl_mcs = int(cfg.get("dl_mcs", 27))
        self.ul_mcs = int(cfg.get("ul_mcs", 27))
        self.dl_mcs_table = int(cfg.get("dl_mcs_table", cfg.get("mcs_table", 2)))
        self.ul_mcs_table = int(cfg.get("ul_mcs_table", cfg.get("mcs_table", 2)))
        self.dl_layers = int(cfg.get("dl_layers", 4))
        self.ul_layers = int(cfg.get("ul_layers", 2))
        if self.dl_layers <= 0 or self.ul_layers <= 0:
            raise SimulatorError("dl_layers and ul_layers must be > 0")
        if self.dl_mcs_table not in MCS_SPECTRAL_EFF_TABLES:
            raise SimulatorError("dl_mcs_table must be one of 1/2/3")
        if self.ul_mcs_table not in MCS_SPECTRAL_EFF_TABLES:
            raise SimulatorError("ul_mcs_table must be one of 1/2/3")

        self.dl_se = self._get_spectral_eff(self.dl_mcs, "DL", self.dl_mcs_table)
        self.ul_se = self._get_spectral_eff(self.ul_mcs, "UL", self.ul_mcs_table)

        self.max_harq_tx = int(cfg.get("max_harq_tx", 5))
        if self.max_harq_tx <= 0:
            raise SimulatorError("max_harq_tx must be > 0")
        harq_default = int(cfg.get("harq_process_count", 16))
        self.dl_harq_process_count = int(cfg.get("dl_harq_process_count", harq_default))
        self.ul_harq_process_count = int(cfg.get("ul_harq_process_count", harq_default))
        if self.dl_harq_process_count <= 0 or self.ul_harq_process_count <= 0:
            raise SimulatorError("dl/ul_harq_process_count must be > 0")

        self.dl_nack_prob = self._read_prob_list(
            cfg.get("dl_nack_prob", [0.10, 0.01, 0.0, 0.0, 0.0])
        )
        self.ul_nack_prob = self._read_prob_list(
            cfg.get("ul_nack_prob", [0.10, 0.01, 0.0, 0.0, 0.0])
        )

        self.overhead_ratio = self._normalize_overhead(cfg.get("overhead_ratio", {}))

        self.dl_flows = self._parse_flows(cfg.get("dl_flows", []), "DL")
        self.ul_flows = self._parse_flows(cfg.get("ul_flows", []), "UL")

        self.sleep_mode = self._normalize_sleep_mode(cfg.get("sleep_mode", "GENIE"))
        force_cdrx_mode = "CDRX" if self.sleep_mode == "CDRX" else "NO_CDRX"
        self.cdrx_cfg = self._build_cdrx_config(cfg, force_mode=force_cdrx_mode)
        cdrx_block = cfg.get("cdrx", {})
        if not isinstance(cdrx_block, dict):
            cdrx_block = {}
        self.drx_mac_ce_mode = self._normalize_drx_mac_ce_mode(
            cdrx_block.get("drx_mac_ce_mode", cfg.get("drx_mac_ce_mode", "OFF"))
        )
        self.drx_mac_ce_guard_mode = self._normalize_drx_mac_ce_guard_mode(
            cdrx_block.get(
                "drx_mac_ce_guard_mode",
                cfg.get("drx_mac_ce_guard_mode", "WAIT_BSR_AFTER_ON_DURATION"),
            )
        )
        self.drx_mac_ce_once_per_cycle = self._cfg_bool(
            cdrx_block.get(
                "drx_mac_ce_once_per_cycle",
                cfg.get("drx_mac_ce_once_per_cycle", True),
            ),
            default=True,
        )

        # If min_*_retx is not explicitly configured:
        # - in CDRX mode, align to HARQ-RTT effective slot value
        # - otherwise use legacy default 4 slots.
        if self.cdrx_cfg.mode == "CDRX":
            # Align to NACK-slot reference timing:
            # min_retx ~= HARQ-RTT effective slots + 1.
            dl_default_min_retx = int(self.cdrx_cfg.harq_rtt_dl_slots) + 1
            ul_default_min_retx = int(self.cdrx_cfg.harq_rtt_ul_slots) + 1
        else:
            dl_default_min_retx = 4
            ul_default_min_retx = 4
        self.min_harq_to_dci_retx_slots = (
            dl_default_min_retx
            if self._cfg_min_harq_to_dci_retx_slots is None
            else int(self._cfg_min_harq_to_dci_retx_slots)
        )
        self.min_pusch_to_dci_retx_slots = (
            ul_default_min_retx
            if self._cfg_min_pusch_to_dci_retx_slots is None
            else int(self._cfg_min_pusch_to_dci_retx_slots)
        )
        if self.cdrx_cfg.mode == "CDRX":
            expected_dl = int(self.cdrx_cfg.harq_rtt_dl_slots) + 1
            expected_ul = int(self.cdrx_cfg.harq_rtt_ul_slots) + 1
            if (
                self._cfg_min_harq_to_dci_retx_slots is not None
                and self.min_harq_to_dci_retx_slots != expected_dl
            ):
                self._warn_config(
                    "CDRX mismatch: min_harq_to_dci_retx_slots "
                    f"({self.min_harq_to_dci_retx_slots}) != "
                    "drx_harq_rtt_timer_dl effective slots + 1 "
                    f"({expected_dl}). "
                    "gNB scheduling uses min_harq_to_dci_retx_slots."
                )
            if (
                self._cfg_min_pusch_to_dci_retx_slots is not None
                and self.min_pusch_to_dci_retx_slots != expected_ul
            ):
                self._warn_config(
                    "CDRX mismatch: min_pusch_to_dci_retx_slots "
                    f"({self.min_pusch_to_dci_retx_slots}) != "
                    "drx_harq_rtt_timer_ul effective slots + 1 "
                    f"({expected_ul}). "
                    "gNB scheduling uses min_pusch_to_dci_retx_slots."
                )
        if min(self.min_harq_to_dci_retx_slots, self.min_pusch_to_dci_retx_slots) < 0:
            raise SimulatorError(
                "min_harq_to_dci_retx_slots/min_pusch_to_dci_retx_slots must be >= 0"
            )
        # compatibility aliases
        self.dl_min_retx = self.min_harq_to_dci_retx_slots
        self.ul_min_retx = self.min_pusch_to_dci_retx_slots
        self.measurement_gaps: List[MeasurementGapConfig] = []
        self.mg_events: List[MeasurementGapEvent] = []
        self.mg_slot_active: List[bool] = [False for _ in range(self.num_slots)]
        self.mg_slot_cfg_ids: List[List[str]] = [[] for _ in range(self.num_slots)]
        self.mg_slot_energy: List[float] = [0.0 for _ in range(self.num_slots)]
        self.mg_slot_power: List[float] = [0.0 for _ in range(self.num_slots)]
        self.mg_marker_slots: set[int] = set()
        self.measurement_gaps = self._build_measurement_gap_configs(cfg)
        self._build_measurement_gap_timeline()

        self._build_drx_cycle_start_slots()

        self.ul_scheduling_mode, self.sr_config_mode = self._normalize_ul_modes(cfg)
        self.sr_resources = self._build_sr_resources(cfg)
        self.sr_opportunity_slots, self.sr_opportunity_by_slot = self._build_sr_opportunities()
        self.sr_opportunity_slots_sorted = sorted(self.sr_opportunity_slots)
        self.sr_tx_slots: set[int] = set()

        # SR-mode UL state machine flags.
        self.ul_sr_pending = False
        self.ul_sr_waiting_grant = False
        self.ul_sr_earliest_ctrl_slot = 0
        self.ul_grant_active = False
        self.ul_last_sr_slot_for_grant: Optional[int] = None
        self.ul_last_nonzero_bsr_slot: Optional[int] = None
        self.ul_last_reported_bsr_bits: Optional[int] = None
        self.drx_on_cycle_seq = 0
        self.last_bsr_report_cycle_seq = -1
        self.drx_mac_ce_last_sent_cycle_seq = -1
        self.drx_mac_ce_sent_for_idle_state = False
        self.pending_drx_mac_ce_apply: Dict[int, List[str]] = {}

        # CDRX runtime state
        self.drx_on_expiry_slot = -1
        self.drx_inact_expiry_slot = -1
        self.drx_short_active = False
        self.drx_short_cycles_left = 0
        self.drx_short_accum_ms: Optional[Fraction] = None
        self.drx_short_next_start_slot = -1
        self.drx_dl_rtt: Dict[int, int] = {}
        self.drx_ul_rtt: Dict[int, int] = {}
        self.drx_dl_retx: Dict[int, int] = {}
        self.drx_ul_retx: Dict[int, int] = {}
        self.drx_dl_rtt_pending_start: Dict[int, int] = {}
        self.drx_ul_rtt_pending_start: Dict[int, int] = {}
        self.drx_dl_retx_pending_start: Dict[int, int] = {}
        self.drx_ul_retx_pending_start: Dict[int, int] = {}
        self.drx_dl_pending_nack: Dict[int, Tuple[HarqPacket, int]] = {}
        self.drx_ul_pending_nack: Dict[int, Tuple[HarqPacket, int]] = {}
        self.drx_dl_rtt_may_need_retx: set[int] = set()
        self.drx_skip_pdcch_slots = 0
        self.drx_last_slot_active = False
        self.cdrx_sleep_plan: Optional[Dict[str, Any]] = None

        self.ue_max_tx_power_dbm = float(cfg.get("ue_max_tx_power_dbm", 23.0))
        self.pusch_tx_required_dbm_at_max_rb = float(
            cfg.get(
                "pusch_tx_required_dbm_at_max_rb",
                cfg.get("ul_tx_required_dbm_at_max_rb", 21.0),
            )
        )
        self.pucch_tx_required_dbm_at_max_rb = float(
            cfg.get(
                "pucch_tx_required_dbm_at_max_rb",
                self.pusch_tx_required_dbm_at_max_rb,
            )
        )
        dbg_graphic_cfg = cfg.get("debug_graphic", {})
        if isinstance(dbg_graphic_cfg, dict):
            self.debug_graphic_show_bsr = self._cfg_bool(
                dbg_graphic_cfg.get("show_bsr", cfg.get("debug_show_bsr", True)),
                default=True,
            )
            self.debug_graphic_show_tbs = self._cfg_bool(
                dbg_graphic_cfg.get("show_tbs", cfg.get("debug_show_tbs", False)),
                default=False,
            )
            self.debug_graphic_show_arrival_detail = self._cfg_bool(
                dbg_graphic_cfg.get(
                    "show_arrival_detail",
                    cfg.get("debug_show_arrival_detail", True),
                ),
                default=True,
            )
            self.debug_graphic_show_axis_max_tbs = self._cfg_bool(
                dbg_graphic_cfg.get(
                    "show_axis_max_tbs",
                    cfg.get("debug_show_axis_max_tbs", True),
                ),
                default=True,
            )
            self.debug_graphic_show_drx_timers = self._cfg_bool(
                dbg_graphic_cfg.get(
                    "show_drx_timers",
                    cfg.get("debug_show_drx_timers", True),
                ),
                default=True,
            )
            self.debug_graphic_show_dci_harq_id = self._cfg_bool(
                dbg_graphic_cfg.get(
                    "show_dci_harq_id",
                    cfg.get("debug_show_dci_harq_id", True),
                ),
                default=True,
            )
            self.debug_graphic_show_all_harq_timers = self._cfg_bool(
                dbg_graphic_cfg.get(
                    "show_all_harq_timers",
                    cfg.get("debug_show_all_harq_timers", False),
                ),
                default=False,
            )
        else:
            self.debug_graphic_show_bsr = self._cfg_bool(
                cfg.get("debug_show_bsr", True),
                default=True,
            )
            self.debug_graphic_show_tbs = self._cfg_bool(
                cfg.get("debug_show_tbs", False),
                default=False,
            )
            self.debug_graphic_show_arrival_detail = self._cfg_bool(
                cfg.get("debug_show_arrival_detail", True),
                default=True,
            )
            self.debug_graphic_show_axis_max_tbs = self._cfg_bool(
                cfg.get("debug_show_axis_max_tbs", True),
                default=True,
            )
            self.debug_graphic_show_drx_timers = self._cfg_bool(
                cfg.get("debug_show_drx_timers", True),
                default=True,
            )
            self.debug_graphic_show_dci_harq_id = self._cfg_bool(
                cfg.get("debug_show_dci_harq_id", True),
                default=True,
            )
            self.debug_graphic_show_all_harq_timers = self._cfg_bool(
                cfg.get("debug_show_all_harq_timers", False),
                default=False,
            )
        self.debug_power = self._cfg_bool(cfg.get("debug_power", False), default=False)

        self.ue_power_model, self.ue_power_selection = self._parse_ue_power_model(
            cfg.get("ue_power_model", {})
        )
        self.ue_power_model_name = str(self.ue_power_selection.get("model", "3GPP_6GR"))
        self.ue_power_dl_profile_id = str(
            self.ue_power_selection.get("dl_profile_id", self.ue_power_selection.get("profile_id", "default"))
        )
        self.ue_power_ul_profile_id = str(
            self.ue_power_selection.get("ul_profile_id", self.ue_power_selection.get("profile_id", "default"))
        )
        self.ue_power_ul_pusch_profile_id = str(
            self.ue_power_selection.get("ul_pusch_profile_id", self.ue_power_ul_profile_id)
        )
        self.ue_power_ul_pucch_profile_id = str(
            self.ue_power_selection.get("ul_pucch_profile_id", self.ue_power_ul_profile_id)
        )
        self.ue_power_dl_profile_matched = bool(
            self.ue_power_selection.get("dl_matched", self.ue_power_selection.get("matched", True))
        )
        self.ue_power_ul_profile_matched = bool(
            self.ue_power_selection.get("ul_matched", self.ue_power_selection.get("matched", True))
        )
        self.ue_power_ul_pusch_profile_matched = bool(
            self.ue_power_selection.get("ul_pusch_matched", self.ue_power_ul_profile_matched)
        )
        self.ue_power_ul_pucch_profile_matched = bool(
            self.ue_power_selection.get("ul_pucch_matched", self.ue_power_ul_profile_matched)
        )
        self.ue_power_dl_inline_override = bool(
            self.ue_power_selection.get(
                "dl_inline_override",
                self.ue_power_selection.get("inline_override", False),
            )
        )
        self.ue_power_ul_inline_override = bool(
            self.ue_power_selection.get(
                "ul_inline_override",
                self.ue_power_selection.get("inline_override", False),
            )
        )
        self.ue_power_ul_profile_match_mode = str(
            self.ue_power_selection.get("ul_profile_match_mode", "IGNORE_BW")
        ).upper()
        ctx_dl = self.ue_power_selection.get("context_dl")
        ctx_ul = self.ue_power_selection.get("context_ul")
        if not isinstance(ctx_dl, dict):
            legacy_ctx = self.ue_power_selection.get("context", {})
            ctx_dl = dict(legacy_ctx) if isinstance(legacy_ctx, dict) else {}
        if not isinstance(ctx_ul, dict):
            legacy_ctx = self.ue_power_selection.get("context", {})
            ctx_ul = dict(legacy_ctx) if isinstance(legacy_ctx, dict) else {}
        self.ue_power_profile_context_dl = dict(ctx_dl)
        self.ue_power_profile_context_ul = dict(ctx_ul)
        ctx_ul_pusch = self.ue_power_selection.get("context_ul_pusch")
        ctx_ul_pucch = self.ue_power_selection.get("context_ul_pucch")
        if not isinstance(ctx_ul_pusch, dict):
            ctx_ul_pusch = dict(self.ue_power_profile_context_ul)
        if not isinstance(ctx_ul_pucch, dict):
            ctx_ul_pucch = dict(self.ue_power_profile_context_ul)
        self.ue_power_profile_context_ul_pusch = dict(ctx_ul_pusch)
        self.ue_power_profile_context_ul_pucch = dict(ctx_ul_pucch)
        self.ue_power_tx = int(self.ue_power_selection.get("tx", self.ul_layers))
        self.ue_power_pusch_tx = int(self.ue_power_selection.get("pusch_tx", self.ue_power_tx))
        self.ue_power_pucch_tx = int(self.ue_power_selection.get("pucch_tx", self.ue_power_tx))
        self.ue_power_profile_id = (
            f"DL:{self.ue_power_dl_profile_id}"
            f"/UL-PUSCH:{self.ue_power_ul_pusch_profile_id}"
            f"/UL-PUCCH:{self.ue_power_ul_pucch_profile_id}"
        )
        self.ue_power_profile_matched = (
            self.ue_power_dl_profile_matched
            and self.ue_power_ul_pusch_profile_matched
            and self.ue_power_ul_pucch_profile_matched
        )
        self.ue_power_profile_inline_override = (
            self.ue_power_dl_inline_override or self.ue_power_ul_inline_override
        )
        self.ue_power_profile_context = {
            "dl": dict(self.ue_power_profile_context_dl),
            "ul": dict(self.ue_power_profile_context_ul),
        }
        dl_power = self.ue_power_model.get("dl", {})
        ul_power = self.ue_power_model.get("ul", {})
        if not isinstance(dl_power, dict):
            dl_power = {}
        if not isinstance(ul_power, dict):
            ul_power = {}
        ul_pusch_power = self.ue_power_model.get("ul_pusch", ul_power)
        ul_pucch_power = self.ue_power_model.get("ul_pucch", ul_power)
        if not isinstance(ul_pusch_power, dict):
            ul_pusch_power = ul_power
        if not isinstance(ul_pucch_power, dict):
            ul_pucch_power = ul_power
        self.ue_power_model_dl = dl_power
        self.ue_power_model_ul = ul_power
        self.ue_power_model_ul_pusch = ul_pusch_power
        self.ue_power_model_ul_pucch = ul_pucch_power
        self.tx_power_curve_pusch = sorted(
            self.ue_power_model_ul_pusch.get("tx_power_curve", []),
            key=lambda x: float(x["dbm"]),
        )
        self.tx_power_curve_pucch = sorted(
            self.ue_power_model_ul_pucch.get("tx_power_curve", []),
            key=lambda x: float(x["dbm"]),
        )
        # Backward-compatible alias (legacy callers): PUSCH curve.
        self.tx_power_curve = sorted(
            self.ue_power_model_ul_pusch.get("tx_power_curve", []),
            key=lambda x: float(x["dbm"]),
        )
        self._build_measurement_gap_timeline()

        self.packet_seq = 0
        self.harq_unit_seq = 0
        self.logs: List[SlotLog] = []
        self.visual_links: List[VisualLink] = []

        # Queues / schedules
        self.dl_queue_bits = 0
        self.ul_queue_bits = 0
        self.burst_seq = 0
        self.dl_burst_seq = 0
        self.ul_burst_seq = 0
        self.flow_burst_seq: Dict[Tuple[str, str], int] = {}
        self.bursts: Dict[int, Burst] = {}
        self.burst_next_tb_index: Dict[int, int] = {}
        self.dl_burst_queue: deque[int] = deque()
        self.ul_burst_queue: deque[int] = deque()
        self.latency_records_dl: List[BurstLatencyRecord] = []
        self.latency_records_ul: List[BurstLatencyRecord] = []

        self.dl_retx_wait: List[HarqPacket] = []
        self.ul_retx_wait: List[HarqPacket] = []
        self.dl_harq_proc_owner: Dict[int, int] = {}
        self.ul_harq_proc_owner: Dict[int, int] = {}
        self.dl_harq_next_proc = 0
        self.ul_harq_next_proc = 0

        self.scheduled_pdsch: Dict[int, HarqPacket] = {}
        self.scheduled_pusch: Dict[int, HarqPacket] = {}
        self.scheduled_pucch: Dict[int, List[DlHarqFeedback]] = {}

        self.stats = {
            "dl_tx_bits": 0,
            "ul_tx_bits": 0,
            "dl_acked_bits": 0,
            "ul_acked_bits": 0,
            "dl_drop_bits": 0,
            "ul_drop_bits": 0,
            "dl_retx_count": 0,
            "ul_retx_count": 0,
            "dl_pdcch_count": 0,
            "ul_pdcch_count": 0,
        }

        self.ue_slot_active_power: List[float] = [0.0 for _ in range(self.num_slots)]
        self.ue_slot_sleep_state: List[str] = ["ACTIVE" for _ in range(self.num_slots)]
        self.ue_slot_total_power: List[float] = [0.0 for _ in range(self.num_slots)]
        self.ue_total_energy = 0.0
        self.ue_active_energy = 0.0
        self.ue_idle_energy = 0.0
        self.ue_avg_power = 0.0

    @staticmethod
    def _cfg_bool(v: Any, default: bool = False) -> bool:
        if v is None:
            return bool(default)
        if isinstance(v, bool):
            return v
        if isinstance(v, (int, float)):
            return bool(v)
        if isinstance(v, str):
            return v.strip().lower() in {"1", "true", "yes", "y", "on"}
        return bool(v)

    def _to_float_expr(self, v: Any, field_name: str, default: float) -> float:
        try:
            if isinstance(v, (int, float)):
                return float(v)
            if isinstance(v, str):
                s = v.strip()
                if not s:
                    raise ValueError("empty string")
                # Fast path: pure float string.
                try:
                    return float(s)
                except Exception:
                    pass

                # Safe arithmetic expression parser: +, -, *, /, parentheses.
                expr = ast.parse(s, mode="eval")

                def _eval(node: ast.AST) -> float:
                    if isinstance(node, ast.Expression):
                        return _eval(node.body)
                    if isinstance(node, ast.Constant):
                        if isinstance(node.value, (int, float)):
                            return float(node.value)
                        raise ValueError("non-numeric constant")
                    if isinstance(node, ast.UnaryOp):
                        if isinstance(node.op, ast.UAdd):
                            return +_eval(node.operand)
                        if isinstance(node.op, ast.USub):
                            return -_eval(node.operand)
                        raise ValueError("unsupported unary operator")
                    if isinstance(node, ast.BinOp):
                        lhs = _eval(node.left)
                        rhs = _eval(node.right)
                        if isinstance(node.op, ast.Add):
                            return lhs + rhs
                        if isinstance(node.op, ast.Sub):
                            return lhs - rhs
                        if isinstance(node.op, ast.Mult):
                            return lhs * rhs
                        if isinstance(node.op, ast.Div):
                            return lhs / rhs
                        raise ValueError("unsupported binary operator")
                    raise ValueError(f"unsupported syntax: {type(node).__name__}")

                return float(_eval(expr))
            return float(v)
        except Exception:
            self._warn_config(f"{field_name}={v!r} is invalid; using {default}.")
            return float(default)

    def _warn_config(self, msg: str) -> None:
        m = str(msg).strip()
        if not m:
            return
        if m not in self.config_warnings:
            self.config_warnings.append(m)

    def _parse_rb_limit(self, raw: Any, field_name: str, bw_max_rb: int) -> Optional[int]:
        if raw is None:
            return None
        try:
            v = int(raw)
        except Exception:
            self._warn_config(
                f"{field_name}={raw!r} is invalid; using BW max RB={bw_max_rb}."
            )
            return None
        if v < 1:
            self._warn_config(
                f"{field_name}={v} is invalid (must be >=1); using BW max RB={bw_max_rb}."
            )
            return None
        if v > int(bw_max_rb):
            self._warn_config(
                f"{field_name}={v} exceeds BW max RB={bw_max_rb}; clamping to {bw_max_rb}."
            )
            return int(bw_max_rb)
        return int(v)

    def _rb_summary_text(self) -> str:
        txt = f"RB DL/UL={self.dl_rb_count}/{self.ul_rb_count}"
        if (self.dl_rb_count != self.dl_rb_count_bw) or (self.ul_rb_count != self.ul_rb_count_bw):
            txt += f" (BW max {self.dl_rb_count_bw}/{self.ul_rb_count_bw})"
        return txt

    @staticmethod
    def _nearest_int_enum(v: int, enum_set: set[int]) -> int:
        return min(enum_set, key=lambda x: (abs(int(x) - int(v)), int(x)))

    @staticmethod
    def _nearest_fraction_enum(v: Fraction, enum_set: set[Fraction]) -> Fraction:
        return min(enum_set, key=lambda x: (abs(x - v), x))

    @staticmethod
    def _normalize_sleep_mode(mode_raw: Any) -> str:
        mode = str(mode_raw).strip().upper()
        if mode in {"GENIE", "AUTO"}:
            return "GENIE"
        if mode in {"CDRX", "DRX"}:
            return "CDRX"
        if mode in {"NO_CDRX", "NOCDRX", "OFF", "ALWAYS_ON"}:
            return "NO_CDRX"
        raise SimulatorError("sleep_mode must be GENIE, CDRX, or NO_CDRX")

    @staticmethod
    def _to_fraction(v: Any, name: str) -> Fraction:
        if isinstance(v, Fraction):
            return v
        if isinstance(v, bool):
            raise SimulatorError(f"{name} must not be boolean")
        if isinstance(v, int):
            return Fraction(v, 1)
        if isinstance(v, float):
            if not math.isfinite(v):
                raise SimulatorError(f"{name} must be finite")
            return Fraction(str(v))
        if isinstance(v, str):
            s = v.strip().lower().replace("_", "")
            if not s:
                raise SimulatorError(f"{name} must not be empty")
            if s.startswith("ms"):
                s = s[2:]
            if s.endswith("ms"):
                s = s[:-2]
            if "over" in s:
                parts = s.split("over")
                if len(parts) != 2:
                    raise SimulatorError(f"{name} invalid fraction: {v}")
                num = int(parts[0].strip())
                den = int(parts[1].strip())
                if den == 0:
                    raise SimulatorError(f"{name} denominator must be > 0")
                return Fraction(num, den)
            if "/" in s:
                parts = s.split("/")
                if len(parts) != 2:
                    raise SimulatorError(f"{name} invalid fraction: {v}")
                num = int(parts[0].strip())
                den = int(parts[1].strip())
                if den == 0:
                    raise SimulatorError(f"{name} denominator must be > 0")
                return Fraction(num, den)
            try:
                return Fraction(s)
            except Exception as exc:  # noqa: BLE001
                raise SimulatorError(f"{name} invalid value: {v}") from exc
        raise SimulatorError(f"{name} has unsupported type: {type(v).__name__}")

    @staticmethod
    def _fraction_floor(v: Fraction) -> int:
        # v is non-negative in all use-sites.
        return v.numerator // v.denominator

    @staticmethod
    def _parse_enum_ms(v: Any, name: str) -> int:
        if isinstance(v, str):
            s = v.strip().lower()
            if s.startswith("ms"):
                s = s[2:]
            try:
                return int(s)
            except Exception as exc:  # noqa: BLE001
                raise SimulatorError(f"{name} must be integer-ms or msX token") from exc
        return int(v)

    @staticmethod
    def _parse_enum_slots(v: Any, name: str) -> int:
        if isinstance(v, str):
            s = v.strip().lower()
            if s.startswith("sl"):
                s = s[2:]
            try:
                return int(s)
            except Exception as exc:  # noqa: BLE001
                raise SimulatorError(f"{name} must be integer-slot or slX token") from exc
        return int(v)

    @staticmethod
    def _parse_ms_fraction_token(v: Any, name: str) -> Fraction:
        if isinstance(v, str):
            s = v.strip().lower().replace("_", "")
            if s.startswith("ms"):
                s = s[2:]
            s = s.replace("dot", ".")
            if s.endswith("ms"):
                s = s[:-2]
            if not s:
                raise SimulatorError(f"{name} must not be empty")
            try:
                return Fraction(s)
            except Exception as exc:  # noqa: BLE001
                raise SimulatorError(f"{name} invalid value: {v}") from exc
        return NR5GSlotSimulator._to_fraction(v, name)

    @staticmethod
    def _ms_fraction_to_token(v: Fraction) -> str:
        if v in MEAS_GAP_MGL_CANON:
            return MEAS_GAP_MGL_CANON[v]
        if v.denominator == 1:
            return f"ms{v.numerator}"
        if v.denominator == 2 and (v.numerator % 2 == 1):
            return f"ms{v.numerator // 2}dot5"
        if v.denominator == 4:
            if v.numerator == 1:
                return "ms0dot25"
            if v.numerator == 2:
                return "ms0dot5"
            if v.numerator == 3:
                return "ms0dot75"
        return f"ms{NR5GSlotSimulator._frac_to_str(v)}"

    @staticmethod
    def _frac_ms_to_us(v_ms: Fraction) -> Fraction:
        return v_ms * 1000

    @staticmethod
    def _ceil_frac_div_by_int(v: Fraction, denom_int: int) -> int:
        if denom_int <= 0:
            return 0
        if v <= 0:
            return 0
        num = v.numerator
        den = v.denominator * denom_int
        return (num + den - 1) // den

    @staticmethod
    def _frac_to_str(v: Fraction, unit: str = "") -> str:
        if v.denominator == 1:
            return f"{v.numerator}{unit}"
        return f"{v.numerator}/{v.denominator}{unit}"

    def _parse_periodicity_from_flow_cfg(
        self, d: Dict[str, Any], flow_id: str
    ) -> Tuple[int, int, str]:
        if "periodicity_fps" in d:
            fps = self._to_fraction(d.get("periodicity_fps"), f"{flow_id}: periodicity_fps")
            if fps <= 0:
                raise SimulatorError(f"{flow_id}: periodicity_fps must be > 0")
            period_us = Fraction(1_000_000, 1) / fps
            if period_us <= 0:
                raise SimulatorError(f"{flow_id}: periodicity from fps must be > 0")
            return int(period_us.numerator), int(period_us.denominator), f"{self._frac_to_str(fps)}fps"

        periodicity_raw = d.get("periodicity_us", 1000)
        period_us = self._to_fraction(periodicity_raw, f"{flow_id}: periodicity_us")
        if period_us <= 0:
            raise SimulatorError(f"{flow_id}: periodicity_us must be > 0")
        return int(period_us.numerator), int(period_us.denominator), "periodicity_us"

    def _parse_drx_cycle_fraction(self, raw: Any, name: str, short_cycle: bool) -> Fraction:
        v = self._to_fraction(raw, name)
        enum_set = DRX_SHORT_CYCLE_MS_ENUM if short_cycle else DRX_LONG_CYCLE_MS_ENUM
        if v <= 0:
            chosen = min(enum_set)
            self._warn_config(
                f"{name}={self._frac_to_str(v, 'ms')} is invalid; "
                f"using {self._frac_to_str(chosen, 'ms')} (38.331)."
            )
            return chosen
        enum_set = DRX_SHORT_CYCLE_MS_ENUM if short_cycle else DRX_LONG_CYCLE_MS_ENUM
        if v not in enum_set:
            chosen = self._nearest_fraction_enum(v, enum_set)
            self._warn_config(
                f"{name}={self._frac_to_str(v, 'ms')} is unsupported by 38.331; "
                f"using nearest {self._frac_to_str(chosen, 'ms')}."
            )
            return chosen
        return v

    def _parse_drx_on_duration(self, c: Dict[str, Any]) -> Fraction:
        if "drx_on_duration_sub_ms" in c:
            sub = int(c.get("drx_on_duration_sub_ms"))
            if not (1 <= sub <= 31):
                clamped = max(1, min(31, sub))
                self._warn_config(
                    f"drx_on_duration_sub_ms={sub} is unsupported (1..31); using {clamped}."
                )
                sub = clamped
            return Fraction(sub, 32)
        if "drx_on_duration_ms" in c:
            ms = self._parse_enum_ms(c.get("drx_on_duration_ms"), "drx_on_duration_ms")
            if ms not in DRX_ON_DURATION_MS_ENUM:
                chosen = self._nearest_int_enum(ms, DRX_ON_DURATION_MS_ENUM)
                self._warn_config(
                    f"drx_on_duration_ms={ms} is unsupported by 38.331; using {chosen}ms."
                )
                ms = chosen
            return Fraction(ms, 1)

        raw = c.get("drx_on_duration_timer", c.get("on_duration", 10))
        if isinstance(raw, dict):
            if "subMilliSeconds" in raw:
                sub = int(raw.get("subMilliSeconds"))
                if not (1 <= sub <= 31):
                    clamped = max(1, min(31, sub))
                    self._warn_config(
                        "drx_on_duration_timer.subMilliSeconds is unsupported; "
                        f"using {clamped}."
                    )
                    sub = clamped
                return Fraction(sub, 32)
            if "milliSeconds" in raw:
                ms = self._parse_enum_ms(raw.get("milliSeconds"), "drx_on_duration_timer.milliSeconds")
                if ms not in DRX_ON_DURATION_MS_ENUM:
                    chosen = self._nearest_int_enum(ms, DRX_ON_DURATION_MS_ENUM)
                    self._warn_config(
                        f"drx_on_duration_timer.milliSeconds={ms} is unsupported; "
                        f"using {chosen}ms."
                    )
                    ms = chosen
                return Fraction(ms, 1)
            self._warn_config(
                "drx_on_duration_timer dict must contain subMilliSeconds or milliSeconds; "
                "using ms10."
            )
            return Fraction(10, 1)

        # Flat numeric/string path:
        if isinstance(raw, str) and raw.strip().lower().startswith("subms"):
            sub = int(raw.strip().lower().replace("subms", "").strip())
            if not (1 <= sub <= 31):
                clamped = max(1, min(31, sub))
                self._warn_config(
                    f"drx_on_duration_timer subms value={sub} is unsupported; using {clamped}."
                )
                sub = clamped
            return Fraction(sub, 32)

        v = self._to_fraction(raw, "drx_on_duration_timer")
        if v < 1:
            sub = int(round(float(v * 32)))
            sub = max(1, min(31, sub))
            snapped = Fraction(sub, 32)
            if snapped != v:
                self._warn_config(
                    f"drx_on_duration_timer={self._frac_to_str(v, 'ms')} is not a 38.331 sub-ms value; "
                    f"using {self._frac_to_str(snapped, 'ms')}."
                )
            return snapped
        if v.denominator != 1:
            ms_in = int(round(float(v)))
            chosen = self._nearest_int_enum(ms_in, DRX_ON_DURATION_MS_ENUM)
            self._warn_config(
                f"drx_on_duration_timer={self._frac_to_str(v, 'ms')} is not integer-ms enum; "
                f"using {chosen}ms."
            )
            return Fraction(chosen, 1)
        ms = int(v)
        if ms not in DRX_ON_DURATION_MS_ENUM:
            chosen = self._nearest_int_enum(ms, DRX_ON_DURATION_MS_ENUM)
            self._warn_config(
                f"drx_on_duration_timer={ms}ms is unsupported by 38.331; using {chosen}ms."
            )
            ms = chosen
        return Fraction(ms, 1)

    def _parse_drx_inactivity_ms(self, c: Dict[str, Any]) -> Fraction:
        raw = c.get("drx_inactivity_timer", c.get("inactivity_ms", 20))
        ms = self._parse_enum_ms(raw, "drx_inactivity_timer")
        if ms < 0:
            self._warn_config(
                f"drx_inactivity_timer={ms}ms is invalid; using 0ms."
            )
            ms = 0
        if ms not in DRX_INACTIVITY_MS_ENUM:
            chosen = self._nearest_int_enum(ms, DRX_INACTIVITY_MS_ENUM)
            self._warn_config(
                f"drx_inactivity_timer={ms}ms is unsupported by 38.331; using {chosen}ms."
            )
            ms = chosen
        return Fraction(ms, 1)

    def _parse_harq_rtt_symbols(self, raw: Any, field_name: str) -> int:
        v: int
        if isinstance(raw, str):
            s = raw.strip().lower()
            if s.startswith("sym"):
                s = s[3:].strip()
            elif s.endswith("sym"):
                s = s[:-3].strip()
            if not s:
                v = 0
            else:
                v = int(float(s))
        else:
            v = int(raw)
        if not (0 <= v <= 448):
            clamped = max(0, min(448, v))
            self._warn_config(
                f"{field_name}={v} symbols is unsupported (0..448); using {clamped}."
            )
            v = clamped
        return v

    @staticmethod
    def _normalize_drx_mac_ce_mode(raw: Any) -> str:
        s = str(raw).strip().upper()
        if s in {"OFF", "DISABLE", "DISABLED", "NONE", "NO"}:
            return "OFF"
        if s in {"DRX_COMMAND", "DRX", "CMD", "DRX_CMD"}:
            return "DRX_COMMAND"
        if s in {"LONG_DRX_COMMAND", "LONG_DRX", "LONG_CMD", "LONG"}:
            return "LONG_DRX_COMMAND"
        raise SimulatorError(
            "drx_mac_ce_mode must be OFF / DRX_COMMAND / LONG_DRX_COMMAND"
        )

    def _normalize_drx_mac_ce_guard_mode(self, raw: Any) -> str:
        s = str(raw).strip().upper()
        if s in {
            "WAIT_BSR_AFTER_ON_DURATION",
            "WAIT_BSR_AFTER_ON",
            "BSR_AFTER_ON",
            "DEFAULT",
            "",
        }:
            return "WAIT_BSR_AFTER_ON_DURATION"
        self._warn_config(
            f"drx_mac_ce_guard_mode={raw} is unsupported; using WAIT_BSR_AFTER_ON_DURATION."
        )
        return "WAIT_BSR_AFTER_ON_DURATION"

    def _build_pdsch_processing_profile(self, cfg: Dict[str, Any]) -> Tuple[int, str, str, Fraction, int]:
        blk = cfg.get("pdsch_processing", {})
        if not isinstance(blk, dict):
            blk = {}

        cap_raw = blk.get("capability", cfg.get("pdsch_processing_capability", 1))
        try:
            capability = int(cap_raw)
        except Exception as exc:
            raise SimulatorError(f"pdsch_processing_capability invalid: {cap_raw}") from exc
        if capability not in {1, 2}:
            raise SimulatorError("pdsch_processing_capability must be 1 or 2")

        mt_raw = blk.get(
            "downlink_mapping_type",
            blk.get(
                "downlinkForPDSCH-MappingType",
                cfg.get(
                    "downlink_mapping_type",
                    cfg.get("downlinkForPDSCH-MappingType", "A"),
                ),
            ),
        )
        mapping_type = str(mt_raw).strip().upper()
        if mapping_type not in {"A", "B"}:
            self._warn_config(
                f"downlink_mapping_type={mt_raw} is unsupported; using 'A'."
            )
            mapping_type = "A"

        dmrs_raw = blk.get(
            "dmrs_additional_position",
            blk.get(
                "dmrs-additionalposition",
                cfg.get(
                    "dmrs_additional_position",
                    cfg.get("dmrs-additionalposition", "pos1"),
                ),
            ),
        )
        dmrs_pos = str(dmrs_raw).strip().lower()
        if dmrs_pos not in {"pos0", "pos1", "pos2", "pos3"}:
            self._warn_config(
                f"dmrs_additional_position={dmrs_raw} is unsupported; using 'pos1'."
            )
            dmrs_pos = "pos1"

        mu = MU_BY_SCS.get(self.scs_khz, None)
        if mu is None:
            raise SimulatorError(f"Unsupported SCS for pdsch processing model: {self.scs_khz}kHz")

        if capability == 1:
            if dmrs_pos == "pos0" and mapping_type in {"A", "B"}:
                n1_sym = PDSCH_N1_CAP1_POS0.get(mu)
            else:
                n1_sym = PDSCH_N1_CAP1_NON_POS0.get(mu)
            if n1_sym is None:
                raise SimulatorError(
                    f"PDSCH capability-1 processing time table does not support mu={mu}"
                )
        else:
            n1_sym = PDSCH_N1_CAP2.get(mu)
            if n1_sym is None:
                # cap2 table is defined up to mu=2 in this simplified model.
                nearest_mu = max(PDSCH_N1_CAP2.keys())
                n1_sym = PDSCH_N1_CAP2[nearest_mu]
                self._warn_config(
                    f"PDSCH capability-2 processing time for mu={mu} is not available; "
                    f"using mu={nearest_mu} value."
                )

        sym_us = Fraction(self.slot_length_us, SYMBOLS_PER_SLOT)
        proc_us_frac = n1_sym * sym_us
        proc_us = int(math.ceil(float(proc_us_frac)))
        return capability, mapping_type, dmrs_pos, n1_sym, proc_us

    def _build_cdrx_config(self, cfg: Dict, force_mode: Optional[str] = None) -> CDRXConfig:
        c = cfg.get("cdrx", {})
        if not isinstance(c, dict):
            c = {}

        mode = "CDRX" if str(force_mode).strip().upper() == "CDRX" else "NO_CDRX"

        if "config_mode" in c and "cdrx_config_mode" not in c:
            self._warn_config(
                "cdrx.config_mode is deprecated; use cdrx.cdrx_config_mode."
            )
        cfg_mode_raw = str(
            c.get(
                "cdrx_config_mode",
                c.get("config_mode", cfg.get("cdrx_config_mode", "MANUAL")),
            )
        ).strip().upper()
        if cfg_mode_raw in {"ALIGN_DL_FLOW", "DL_FLOW_ALIGN", "ALIGN_FLOW"}:
            cfg_mode = "ALIGN_DL_FLOW"
        else:
            cfg_mode = "MANUAL"
        if mode != "CDRX":
            cfg_mode = "MANUAL"

        on_duration_ms = self._parse_drx_on_duration(c)
        inactivity_ms = self._parse_drx_inactivity_ms(c)

        # 38.331: HARQ-RTT timer values are symbol-domain.
        # This simulator is slot-based, so symbols are converted by ceil(sym/14).
        # Legacy slot keys (harq_rtt_*_slots) are still accepted for compatibility.
        dl_legacy_slots = c.get("harq_rtt_dl_slots", cfg.get("harq_rtt_dl_slots", None))
        ul_legacy_slots = c.get("harq_rtt_ul_slots", cfg.get("harq_rtt_ul_slots", None))

        dl_sym_raw = c.get(
            "drx_harq_rtt_timer_dl_symbols",
            c.get(
                "drx_harq_rtt_timer_dl",
                cfg.get("drx_harq_rtt_timer_dl_symbols", cfg.get("drx_harq_rtt_timer_dl", 112)),
            ),
        )
        ul_sym_raw = c.get(
            "drx_harq_rtt_timer_ul_symbols",
            c.get(
                "drx_harq_rtt_timer_ul",
                cfg.get("drx_harq_rtt_timer_ul_symbols", cfg.get("drx_harq_rtt_timer_ul", 112)),
            ),
        )
        if dl_legacy_slots is not None:
            if "drx_harq_rtt_timer_dl_symbols" not in c and "drx_harq_rtt_timer_dl" not in c:
                self._warn_config(
                    "harq_rtt_dl_slots is deprecated; use drx_harq_rtt_timer_dl (symbols)."
                )
                dl_sym_raw = int(dl_legacy_slots) * SYMBOLS_PER_SLOT
        if ul_legacy_slots is not None:
            if "drx_harq_rtt_timer_ul_symbols" not in c and "drx_harq_rtt_timer_ul" not in c:
                self._warn_config(
                    "harq_rtt_ul_slots is deprecated; use drx_harq_rtt_timer_ul (symbols)."
                )
                ul_sym_raw = int(ul_legacy_slots) * SYMBOLS_PER_SLOT

        harq_rtt_dl_sym = self._parse_harq_rtt_symbols(
            dl_sym_raw, "drx_harq_rtt_timer_dl"
        )
        harq_rtt_ul_sym = self._parse_harq_rtt_symbols(
            ul_sym_raw, "drx_harq_rtt_timer_ul"
        )
        harq_rtt_dl_slots = int(math.ceil(harq_rtt_dl_sym / float(SYMBOLS_PER_SLOT)))
        harq_rtt_ul_slots = int(math.ceil(harq_rtt_ul_sym / float(SYMBOLS_PER_SLOT)))

        retrans_dl_slots = self._parse_enum_slots(
            c.get("drx_retransmission_timer_dl", c.get("retrans_dl_slots", cfg.get("drx_retransmission_timer_dl", "sl16"))),
            "drx_retransmission_timer_dl",
        )
        retrans_ul_slots = self._parse_enum_slots(
            c.get("drx_retransmission_timer_ul", c.get("retrans_ul_slots", cfg.get("drx_retransmission_timer_ul", "sl16"))),
            "drx_retransmission_timer_ul",
        )
        if retrans_dl_slots not in DRX_RETX_SLOT_ENUM:
            chosen = self._nearest_int_enum(retrans_dl_slots, DRX_RETX_SLOT_ENUM)
            self._warn_config(
                f"drx_retransmission_timer_dl=sl{retrans_dl_slots} is unsupported by 38.331; "
                f"using sl{chosen}."
            )
            retrans_dl_slots = chosen
        if retrans_ul_slots not in DRX_RETX_SLOT_ENUM:
            chosen = self._nearest_int_enum(retrans_ul_slots, DRX_RETX_SLOT_ENUM)
            self._warn_config(
                f"drx_retransmission_timer_ul=sl{retrans_ul_slots} is unsupported by 38.331; "
                f"using sl{chosen}."
            )
            retrans_ul_slots = chosen

        if cfg_mode == "ALIGN_DL_FLOW":
            align_flow_id = str(
                c.get("align_flow_id", cfg.get("cdrx_align_flow_id", ""))
            ).strip()
            target_flow: Optional[Flow] = None
            if align_flow_id:
                for f in self.dl_flows:
                    if f.flow_id == align_flow_id:
                        target_flow = f
                        break
                if target_flow is None:
                    raise SimulatorError(
                        f"cdrx align_flow_id={align_flow_id} not found in DL flows"
                    )
            else:
                target_flow = self.dl_flows[0] if self.dl_flows else None
            if target_flow is None:
                raise SimulatorError("CDRX ALIGN_DL_FLOW mode requires at least one DL flow")

            flow_period_ms = Fraction(
                target_flow.periodicity_us_num, target_flow.periodicity_us_den * 1000
            )
            long_cycle_ms = self._parse_drx_cycle_fraction(
                flow_period_ms, "drx_long_cycle", short_cycle=False
            )
            target_slot = int(
                math.ceil(target_flow.offset_us / float(self.slot_length_us))
            )
            target_ms = Fraction(target_slot * self.slot_length_us, 1000)
            phase = target_ms % long_cycle_ms
            start_offset_floor = Fraction(self._fraction_floor(phase), 1)
            slot_offset_ms = phase - start_offset_floor
            slot_offset_ticks = int(round(float(slot_offset_ms * 32)))
            slot_offset_ticks = max(0, min(31, slot_offset_ticks))
            slot_offset_ms = Fraction(slot_offset_ticks, 32)
            start_offset_ms = start_offset_floor
            short_cycle_ms = None
            short_timer = 0
            align_flow = target_flow.flow_id
        else:
            long_cycle_ms = self._parse_drx_cycle_fraction(
                c.get("drx_long_cycle", cfg.get("drx_long_cycle", "ms160")),
                "drx_long_cycle",
                short_cycle=False,
            )
            start_offset_ms = self._to_fraction(
                c.get("drx_start_offset", cfg.get("drx_start_offset", 0)),
                "drx_start_offset",
            )
            if start_offset_ms < 0:
                self._warn_config(
                    f"drx_start_offset={self._frac_to_str(start_offset_ms, 'ms')} is invalid; using 0ms."
                )
                start_offset_ms = Fraction(0, 1)
            if start_offset_ms >= long_cycle_ms and long_cycle_ms > 0:
                normalized = start_offset_ms % long_cycle_ms
                self._warn_config(
                    f"drx_start_offset={self._frac_to_str(start_offset_ms, 'ms')} is out of range; "
                    f"using {self._frac_to_str(normalized, 'ms')}."
                )
                start_offset_ms = normalized

            if "drx_slot_offset" in c or "drx_slot_offset" in cfg:
                slot_raw = c.get("drx_slot_offset", cfg.get("drx_slot_offset", 0))
                slot_ticks = int(slot_raw)
                if not (0 <= slot_ticks <= 31):
                    clamped = max(0, min(31, slot_ticks))
                    self._warn_config(
                        f"drx_slot_offset={slot_ticks} is unsupported (0..31); using {clamped}."
                    )
                    slot_ticks = clamped
                slot_offset_ms = Fraction(slot_ticks, 32)
            else:
                slot_offset_ms = self._to_fraction(
                    c.get("drx_slot_offset_ms", cfg.get("drx_slot_offset_ms", 0)),
                    "drx_slot_offset_ms",
                )
                if slot_offset_ms < 0 or slot_offset_ms >= 1:
                    self._warn_config(
                        f"drx_slot_offset_ms={self._frac_to_str(slot_offset_ms, 'ms')} is out of [0,1)ms; using 0ms."
                    )
                    slot_offset_ms = Fraction(0, 1)
                ticks = int(round(float(slot_offset_ms * 32)))
                ticks = max(0, min(31, ticks))
                if Fraction(ticks, 32) != slot_offset_ms:
                    self._warn_config(
                        f"drx_slot_offset_ms={self._frac_to_str(slot_offset_ms, 'ms')} is not 1/32ms aligned; "
                        f"using {ticks}/32ms."
                    )
                slot_offset_ms = Fraction(ticks, 32)

            short_raw = c.get("drx_short_cycle", cfg.get("drx_short_cycle", None))
            if short_raw is None:
                short_cycle_ms = self._parse_drx_cycle_fraction(Fraction(10, 1), "drx_short_cycle", short_cycle=True)
                short_timer = int(c.get("drx_short_cycle_timer", cfg.get("drx_short_cycle_timer", 2)))
            else:
                if isinstance(short_raw, str) and short_raw.strip().upper() in {"NONE", "OFF", "DISABLE"}:
                    short_cycle_ms = None
                    short_timer = 0
                else:
                    short_cycle_ms = self._parse_drx_cycle_fraction(
                        short_raw, "drx_short_cycle", short_cycle=True
                    )
                    short_timer = int(c.get("drx_short_cycle_timer", cfg.get("drx_short_cycle_timer", 2)))
            align_flow = None

        if short_cycle_ms is not None:
            if short_timer <= 0:
                short_cycle_ms = None
                short_timer = 0
            if short_cycle_ms is not None:
                ratio = long_cycle_ms / short_cycle_ms
                if ratio.denominator != 1:
                    self._warn_config(
                        "drx_long_cycle is not an integer multiple of drx_short_cycle; "
                        "disabling shortDRX."
                    )
                    short_cycle_ms = None
                    short_timer = 0
                if short_cycle_ms is not None and (not (1 <= short_timer <= 16)):
                    clamped = max(1, min(16, short_timer))
                    self._warn_config(
                        f"drx_short_cycle_timer={short_timer} is unsupported (1..16); using {clamped}."
                    )
                    short_timer = clamped
        else:
            short_timer = 0

        return CDRXConfig(
            mode=mode,
            config_mode=cfg_mode,
            on_duration_ms=on_duration_ms,
            inactivity_ms=inactivity_ms,
            harq_rtt_dl_symbols=harq_rtt_dl_sym,
            harq_rtt_ul_symbols=harq_rtt_ul_sym,
            harq_rtt_dl_slots=harq_rtt_dl_slots,
            harq_rtt_ul_slots=harq_rtt_ul_slots,
            retrans_dl_slots=retrans_dl_slots,
            retrans_ul_slots=retrans_ul_slots,
            long_cycle_ms=long_cycle_ms,
            start_offset_ms=start_offset_ms,
            slot_offset_ms=slot_offset_ms,
            short_cycle_ms=short_cycle_ms,
            short_cycle_timer=short_timer,
            align_flow_id=align_flow,
        )

    def _build_drx_cycle_start_slots(self) -> None:
        self.drx_long_on_start_slots: List[int] = []
        self.drx_long_on_start_slot_set: set[int] = set()
        self.drx_cycle_accum_ms = Fraction(0, 1)
        self.drx_cycle_step_ms = self.cdrx_cfg.long_cycle_ms
        self.drx_next_on_start_us = Fraction(10**18, 1)
        self.drx_short_next_on_start_us: Optional[Fraction] = None

        if self.cdrx_cfg.mode != "CDRX":
            return

        # Long-cycle schedule for whole simulation.
        accum = self.cdrx_cfg.start_offset_ms
        sim_end_us = self.num_slots * self.slot_length_us
        seen = 0
        while seen < (self.num_slots * 4 + 1024):
            on_ms = Fraction(self._fraction_floor(accum), 1) + self.cdrx_cfg.slot_offset_ms
            on_us = self._frac_ms_to_us(on_ms)
            slot = self._ceil_frac_div_by_int(on_us, self.slot_length_us)
            if slot >= self.num_slots:
                break
            if slot >= 0 and slot not in self.drx_long_on_start_slot_set:
                self.drx_long_on_start_slots.append(slot)
                self.drx_long_on_start_slot_set.add(slot)
            accum += self.cdrx_cfg.long_cycle_ms
            seen += 1
            if on_us > sim_end_us * 2:
                break

        self.drx_long_on_start_slots.sort()

    @staticmethod
    def _normalize_sr_config_mode(mode_raw: str) -> str:
        mode = str(mode_raw).strip().upper()
        if mode in {"MANUAL", "USER", "USER_DEFINED", "USER_CONFIGURED"}:
            return "MANUAL"
        if mode in {
            "ALIGN_UL_FLOW",
            "UL_FLOW_ALIGN",
            "ALIGN_FLOW",
            "ALIGN_TRAFFIC",
            "ALIGNED",
            "ALIGN",
            "UPLINK_TRAFFIC_ALIGNED_SR",
            "TRAFFIC_ALIGNED_SR",
        }:
            return "ALIGN_UL_FLOW"
        if mode in {"ALIGN_DRX", "DRX_ALIGNED", "DRX_ALIGN", "ALIGN_CDRX"}:
            return "ALIGN_DRX"
        if mode in {"ALWAYS", "ALWAYS_SR", "ALWAY_SR", "EVERY_UL"}:
            return "ALWAYS"
        raise SimulatorError(
            "sr_config_mode must be one of "
            "MANUAL / ALIGN_UL_FLOW(UL_FLOW_ALIGN, ALIGN_FLOW) / ALIGN_DRX / ALWAYS"
        )

    def _get_sr_cfg_block(self, cfg: Dict) -> Dict[str, Any]:
        raw = cfg.get("sr_resources", [])
        if isinstance(raw, dict):
            block = dict(raw)
            if "sr_config_mode" not in block and "config_mode" in block:
                self._warn_config(
                    "sr_resources.config_mode is deprecated; use sr_resources.sr_config_mode."
                )
                block["sr_config_mode"] = block.get("config_mode")
            if "resources" not in block:
                block["resources"] = []
            if not isinstance(block.get("resources"), list):
                self._warn_config("sr_resources.resources must be a list; treating as empty list.")
                block["resources"] = []
            return block

        # Backward compatibility path: sr_resources as list + top-level sr_config_mode.
        if "sr_config_mode" in cfg:
            self._warn_config(
                "top-level sr_config_mode is deprecated; move it to sr_resources.sr_config_mode."
            )
        resources = raw if isinstance(raw, list) else []
        return {
            "sr_config_mode": cfg.get("sr_config_mode", "MANUAL"),
            "align_flow_id": cfg.get("sr_align_flow_id", cfg.get("align_flow_id", "")),
            "resources": resources,
        }

    def _normalize_ul_modes(self, cfg: Dict) -> Tuple[str, str]:
        ul_raw = str(cfg.get("ul_scheduling_mode", "GENIE")).strip().upper()
        sr_cfg_block = self._get_sr_cfg_block(cfg)
        sr_raw = sr_cfg_block.get("sr_config_mode", "MANUAL")
        sr_mode = self._normalize_sr_config_mode(str(sr_raw))

        if ul_raw in {"IDEAL", "GENIE", "GENIE_UPLINK", "GENIE_UPLINK_MODE"}:
            return "GENIE", sr_mode
        if ul_raw == "SR":
            return "SR", sr_mode
        if ul_raw in {"SR_MANUAL", "MANUAL_SR", "USER_SR"}:
            return "SR", "MANUAL"
        if ul_raw in {
            "SR_ALIGNED",
            "ALIGN_TRAFFIC_SR",
            "UPLINK_TRAFFIC_ALIGNED_SR",
            "TRAFFIC_ALIGNED_SR",
        }:
            return "SR", "ALIGN_UL_FLOW"
        if ul_raw in {"SR_ALWAYS", "ALWAYS_SR", "ALWAY_SR"}:
            return "SR", "ALWAYS"
        if ul_raw in {"SR_ALIGN_DRX", "ALIGN_DRX_SR", "DRX_ALIGNED_SR"}:
            return "SR", "ALIGN_DRX"

        raise SimulatorError(
            "ul_scheduling_mode must be GENIE/IDEAL, SR, SR_MANUAL, "
            "UPLINK_TRAFFIC_ALIGNED_SR, SR_ALIGN_DRX, or ALWAYS_SR"
        )

    @staticmethod
    def _read_prob_list(v: List[float]) -> List[float]:
        if not isinstance(v, list) or len(v) == 0:
            raise SimulatorError("NACK probability must be a non-empty list")
        out = []
        for p in v:
            pf = float(p)
            if pf < 0.0 or pf > 1.0:
                raise SimulatorError("NACK probabilities must be in [0, 1]")
            out.append(pf)
        return out

    @staticmethod
    def _parse_align_flow_ids(raw: Any) -> List[str]:
        ids: List[str] = []
        if raw is None:
            return ids

        if isinstance(raw, list):
            for item in raw:
                sid = str(item).strip()
                if sid:
                    ids.append(sid)
        elif isinstance(raw, str):
            txt = raw.strip()
            if txt:
                # Allow comma-separated string as a convenience.
                if "," in txt:
                    for tok in txt.split(","):
                        sid = tok.strip()
                        if sid:
                            ids.append(sid)
                else:
                    ids.append(txt)
        else:
            sid = str(raw).strip()
            if sid:
                ids.append(sid)

        out: List[str] = []
        seen: set[str] = set()
        for fid in ids:
            if fid in seen:
                continue
            seen.add(fid)
            out.append(fid)
        return out

    def _parse_flows(self, items: List[Dict], direction: str) -> List[Flow]:
        flows: List[Flow] = []
        for i, d in enumerate(items):
            flow_id = str(d.get("id", f"{direction.lower()}_flow_{i+1}"))
            p_num, p_den, p_src = self._parse_periodicity_from_flow_cfg(d, flow_id)
            offset_us = int(float(d.get("offset_us", 0)))
            data_rate_kbps = float(d.get("data_rate_kbps", 0))
            if offset_us < 0:
                raise SimulatorError(f"{flow_id}: offset_us must be >= 0")
            if data_rate_kbps < 0:
                raise SimulatorError(f"{flow_id}: data_rate_kbps must be >= 0")
            flows.append(
                Flow(
                    flow_id=flow_id,
                    periodicity_us_num=p_num,
                    periodicity_us_den=p_den,
                    data_rate_kbps=data_rate_kbps,
                    offset_us=offset_us,
                    periodicity_src=p_src,
                )
            )
        return flows

    def _first_ul_ctrl_slot_index(self) -> int:
        for s in range(self.num_slots):
            if self._slot_has_ul_ctrl(self.slot_type(s)):
                return s
        return 0

    def _default_sr_resource(self) -> SRResource:
        first_ul_slot = self._first_ul_ctrl_slot_index()
        return SRResource(
            sr_id="sr1",
            periodicity_us_num=max(1, int(10 * self.slot_length_us)),  # default sl10
            periodicity_us_den=1,
            offset_us=first_ul_slot * self.slot_length_us,
        )

    def _validate_sr_resource_standard(self, res: SRResource, source: str) -> None:
        p_num = max(1, int(res.periodicity_us_num))
        p_den = max(1, int(res.periodicity_us_den))
        p_slots = Fraction(p_num, p_den * self.slot_length_us)

        if p_slots < 1:
            self._warn_config(
                f"SR[{res.sr_id}] ({source}) periodicity="
                f"{self._frac_to_str(Fraction(p_num, p_den), 'us')} is <1 slot "
                "(symbol-level SR such as sym2/sym6or7 is not modeled)."
            )
        elif p_slots.denominator != 1:
            nearest = self._nearest_int_enum(int(round(float(p_slots))), SR_PERIODICITY_SLOT_ENUM)
            self._warn_config(
                f"SR[{res.sr_id}] ({source}) periodicity="
                f"{self._frac_to_str(Fraction(p_num, p_den), 'us')} "
                f"= {self._frac_to_str(p_slots, 'slots')} is not a 38.331 slN value; "
                f"nearest is sl{nearest}."
            )
        else:
            n = int(p_slots)
            if n not in SR_PERIODICITY_SLOT_ENUM:
                nearest = self._nearest_int_enum(n, SR_PERIODICITY_SLOT_ENUM)
                self._warn_config(
                    f"SR[{res.sr_id}] ({source}) periodicity=sl{n} is unsupported by 38.331; "
                    f"nearest is sl{nearest}."
                )
            else:
                if self.slot_length_us > 0:
                    if (int(res.offset_us) % int(self.slot_length_us)) != 0:
                        self._warn_config(
                            f"SR[{res.sr_id}] ({source}) offset_us={res.offset_us} is not slot-aligned; "
                            "38.331 slN offset is slot-based."
                        )
                    else:
                        off_slots = int(res.offset_us) // int(self.slot_length_us)
                        if off_slots >= n:
                            self._warn_config(
                                f"SR[{res.sr_id}] ({source}) offset slot={off_slots} exceeds sl{n} offset range "
                                f"(0..{n - 1}); effective phase is {off_slots % n}."
                            )

    def _build_sr_resources(self, cfg: Dict) -> List[SRResource]:
        if self.ul_scheduling_mode != "SR":
            return []

        sr_cfg_block = self._get_sr_cfg_block(cfg)
        align_flow_ids_cfg = self._parse_align_flow_ids(
            sr_cfg_block.get(
                "align_flow_id",
                cfg.get("sr_align_flow_id", cfg.get("align_flow_id", "")),
            )
        )
        resources: List[SRResource] = []
        mode = self.sr_config_mode
        if mode == "ALWAYS":
            return resources
        if mode == "ALIGN_DRX":
            if self.cdrx_cfg.mode != "CDRX":
                # Fall back gracefully when CDRX is disabled.
                fallback = [self._default_sr_resource()]
                for r in fallback:
                    self._validate_sr_resource_standard(r, "ALIGN_DRX(fallback)")
                return fallback
            first = self.drx_long_on_start_slots[0] if self.drx_long_on_start_slots else 0
            first_ul = self._find_next_slot_for_pucch(first)
            if first_ul is None:
                first_ul = self._first_ul_ctrl_slot_index()
            p_us = int(
                max(
                    1,
                    round(float(self.cdrx_cfg.long_cycle_ms) * 1000.0),
                )
            )
            resources.append(
                SRResource(
                    sr_id="sr_drx",
                    periodicity_us_num=p_us,
                    periodicity_us_den=1,
                    offset_us=first_ul * self.slot_length_us,
                )
            )
            for r in resources:
                self._validate_sr_resource_standard(r, "ALIGN_DRX")
            return resources
        if mode == "ALIGN_UL_FLOW":
            if not self.ul_flows:
                self._warn_config(
                    "SR ALIGN_UL_FLOW is selected but UL flow list is empty; using default SR resource."
                )
                resources.append(self._default_sr_resource())
            else:
                selected_flows: List[Flow] = []
                if align_flow_ids_cfg:
                    by_id = {f.flow_id: f for f in self.ul_flows}
                    missing: List[str] = []
                    for fid in align_flow_ids_cfg:
                        f = by_id.get(fid)
                        if f is None:
                            missing.append(fid)
                            continue
                        selected_flows.append(f)
                    if missing:
                        self._warn_config(
                            "sr_resources.align_flow_id contains unknown UL flow ids: "
                            f"{missing}. Unknown ids are ignored."
                        )
                    if not selected_flows:
                        fallback = self.ul_flows[0]
                        self._warn_config(
                            "No valid flow id remains in sr_resources.align_flow_id; "
                            f"using first UL flow ({fallback.flow_id})."
                        )
                        selected_flows = [fallback]
                else:
                    selected_flows = [self.ul_flows[0]]

                used_sr_ids: set[str] = set()
                for idx, target_flow in enumerate(selected_flows, start=1):
                    token = re.sub(r"[^A-Za-z0-9_]+", "_", target_flow.flow_id).strip("_")
                    if not token:
                        token = f"flow{idx}"
                    sr_id = f"sr_{token}"
                    suffix = 2
                    while sr_id in used_sr_ids:
                        sr_id = f"sr_{token}_{suffix}"
                        suffix += 1
                    used_sr_ids.add(sr_id)
                    resources.append(
                        SRResource(
                            sr_id=sr_id,
                            periodicity_us_num=max(1, int(target_flow.periodicity_us_num)),
                            periodicity_us_den=max(1, int(target_flow.periodicity_us_den)),
                            offset_us=max(0, int(target_flow.offset_us)),
                        )
                    )
        else:
            raw_list = sr_cfg_block.get("resources", [])
            if isinstance(raw_list, list):
                for i, r in enumerate(raw_list):
                    if not isinstance(r, dict):
                        continue
                    sr_id = str(r.get("id", f"sr{i+1}"))
                    if "periodicity_us" in r:
                        p_frac = self._to_fraction(
                            r.get("periodicity_us", 0),
                            f"{sr_id}: periodicity_us",
                        )
                    elif "periodicity_fps" in r:
                        fps = self._to_fraction(r.get("periodicity_fps"), f"{sr_id}: periodicity_fps")
                        if fps <= 0:
                            raise SimulatorError(f"{sr_id}: periodicity_fps must be > 0")
                        p_frac = Fraction(1_000_000, 1) / fps
                    else:
                        periodicity_ms = float(r.get("periodicity_ms", 0.0))
                        p_frac = Fraction(str(periodicity_ms * 1000.0))
                    periodicity_us_num = int(p_frac.numerator)
                    periodicity_us_den = int(p_frac.denominator)
                    offset_us = int(float(r.get("offset_us", 0)))
                    if periodicity_us_num <= 0:
                        raise SimulatorError(f"{sr_id}: SR periodicity must be > 0")
                    if offset_us < 0:
                        raise SimulatorError(f"{sr_id}: SR offset_us must be >= 0")
                    resources.append(
                        SRResource(
                            sr_id=sr_id,
                            periodicity_us_num=periodicity_us_num,
                            periodicity_us_den=periodicity_us_den,
                            offset_us=offset_us,
                        )
                    )

        if not resources:
            resources.append(self._default_sr_resource())
        for r in resources:
            self._validate_sr_resource_standard(r, mode)
        return resources

    def _build_sr_opportunities(self) -> Tuple[set[int], Dict[int, List[str]]]:
        slots: set[int] = set()
        by_slot: Dict[int, List[str]] = {}
        if self.ul_scheduling_mode != "SR":
            return slots, by_slot

        if self.sr_config_mode == "ALWAYS":
            for s in range(self.num_slots):
                if self._slot_has_ul_ctrl(self.slot_type(s)):
                    slots.add(s)
                    by_slot[s] = ["sr_always"]
            return slots, by_slot
        if self.sr_config_mode == "ALIGN_DRX":
            if self.drx_long_on_start_slots:
                for s0 in self.drx_long_on_start_slots:
                    occ_slot = self._find_next_slot_for_pucch(s0)
                    if occ_slot is None:
                        continue
                    slots.add(occ_slot)
                    by_slot.setdefault(occ_slot, []).append("sr_drx")
                return slots, by_slot

        sim_end_us = self.num_slots * self.slot_length_us
        for res in self.sr_resources:
            t_us = max(0, int(res.offset_us))
            p_num = max(1, int(res.periodicity_us_num))
            p_den = max(1, int(res.periodicity_us_den))
            p_base = p_num // p_den
            p_rem = p_num % p_den
            p_acc = 0
            while t_us < sim_end_us:
                # SR opportunity must be at/after traffic time point.
                # Use ceil so an arrival in the middle of a slot does not map
                # to an earlier same-slot PUCCH position.
                start_slot = int(math.ceil(t_us / float(self.slot_length_us)))
                occ_slot = self._find_next_slot_for_pucch(start_slot)
                if occ_slot is None:
                    break
                slots.add(occ_slot)
                by_slot.setdefault(occ_slot, []).append(res.sr_id)
                t_us += p_base
                p_acc += p_rem
                if p_acc >= p_den:
                    carry = p_acc // p_den
                    t_us += carry
                    p_acc -= carry * p_den
        return slots, by_slot

    def _get_measurement_gap_cfg_block(self, cfg: Dict) -> Dict[str, Any]:
        raw = cfg.get("measurement_gaps", cfg.get("measurement_gap", {}))
        if isinstance(raw, dict):
            block = dict(raw)
            if "mg_config_mode" not in block and "config_mode" in block:
                self._warn_config(
                    "measurement_gaps.config_mode is deprecated; use measurement_gaps.mg_config_mode."
                )
                block["mg_config_mode"] = block.get("config_mode")
            if "configs" not in block and "resources" in block:
                block["configs"] = block.get("resources")
            if "configs" not in block:
                block["configs"] = []
            if not isinstance(block.get("configs"), list):
                self._warn_config("measurement_gaps.configs must be a list; treating as empty list.")
                block["configs"] = []
            return block

        if isinstance(raw, list):
            return {
                "mg_config_mode": cfg.get("mg_config_mode", "MANUAL"),
                "configs": raw,
            }
        return {
            "mg_config_mode": cfg.get("mg_config_mode", "MANUAL"),
            "configs": [],
        }

    def _build_measurement_gap_configs(self, cfg: Dict) -> List[MeasurementGapConfig]:
        block = self._get_measurement_gap_cfg_block(cfg)
        mode = str(block.get("mg_config_mode", "MANUAL")).strip().upper()
        if mode != "MANUAL":
            self._warn_config(
                f"measurement_gaps.mg_config_mode={mode} is unsupported; using MANUAL."
            )
        raw_cfgs = block.get("configs", [])
        if not isinstance(raw_cfgs, list):
            raw_cfgs = []

        out: List[MeasurementGapConfig] = []
        used_ids: set[str] = set()
        for i, item in enumerate(raw_cfgs):
            if not isinstance(item, dict):
                continue
            mg_id = str(item.get("id", f"mg{i+1}")).strip() or f"mg{i+1}"
            base = mg_id
            suffix = 2
            while mg_id in used_ids:
                mg_id = f"{base}_{suffix}"
                suffix += 1
            used_ids.add(mg_id)

            gap_offset = int(item.get("gapOffset", item.get("gap_offset", 0)))
            if gap_offset < 0:
                self._warn_config(f"MG[{mg_id}] gapOffset={gap_offset} is <0; using 0.")
                gap_offset = 0
            if gap_offset > 159:
                self._warn_config(f"MG[{mg_id}] gapOffset={gap_offset} is >159; using 159.")
                gap_offset = 159

            mgl_raw = item.get("mgl", "ms3")
            mgrp_raw = item.get("mgrp", "ms40")
            mgta_raw = item.get("mgta", "ms0")

            mgl = self._parse_ms_fraction_token(mgl_raw, f"MG[{mg_id}].mgl")
            if mgl not in MEAS_GAP_MGL_MS_ENUM:
                chosen = self._nearest_fraction_enum(mgl, MEAS_GAP_MGL_MS_ENUM)
                self._warn_config(
                    f"MG[{mg_id}] mgl={self._ms_fraction_to_token(mgl)} is unsupported by 38.331; "
                    f"using nearest {self._ms_fraction_to_token(chosen)}."
                )
                mgl = chosen

            mgrp = self._parse_ms_fraction_token(mgrp_raw, f"MG[{mg_id}].mgrp")
            if mgrp not in MEAS_GAP_MGRP_MS_ENUM:
                chosen = self._nearest_fraction_enum(mgrp, MEAS_GAP_MGRP_MS_ENUM)
                self._warn_config(
                    f"MG[{mg_id}] mgrp={self._ms_fraction_to_token(mgrp)} is unsupported by 38.331; "
                    f"using nearest {self._ms_fraction_to_token(chosen)}."
                )
                mgrp = chosen

            mgta = self._parse_ms_fraction_token(mgta_raw, f"MG[{mg_id}].mgta")
            if mgta not in MEAS_GAP_MGTA_MS_ENUM:
                chosen = self._nearest_fraction_enum(mgta, MEAS_GAP_MGTA_MS_ENUM)
                self._warn_config(
                    f"MG[{mg_id}] mgta={self._ms_fraction_to_token(mgta)} is unsupported by 38.331; "
                    f"using nearest {self._ms_fraction_to_token(chosen)}."
                )
                mgta = chosen

            out.append(
                MeasurementGapConfig(
                    mg_id=mg_id,
                    gap_offset_slots=gap_offset,
                    mgl_ms=mgl,
                    mgrp_ms=mgrp,
                    mgta_ms=mgta,
                    mgl_token=self._ms_fraction_to_token(mgl),
                )
            )
        return out

    def _build_measurement_gap_timeline(self) -> None:
        self.mg_events = []
        self.mg_slot_active = [False for _ in range(self.num_slots)]
        self.mg_slot_cfg_ids = [[] for _ in range(self.num_slots)]
        self.mg_slot_energy = [0.0 for _ in range(self.num_slots)]
        self.mg_slot_power = [0.0 for _ in range(self.num_slots)]
        self.mg_marker_slots = set()

        if not self.measurement_gaps:
            return

        sim_end_us = Fraction(self.num_slots * self.slot_length_us, 1)
        slot_us = Fraction(self.slot_length_us, 1)
        dl_model = getattr(self, "ue_power_model_dl", {})
        if not isinstance(dl_model, dict):
            dl_model = {}
        mg_energy_map = dl_model.get("measurement_gap_energy", {})
        if not isinstance(mg_energy_map, dict):
            mg_energy_map = {}

        for mg in self.measurement_gaps:
            period_us = self._frac_ms_to_us(mg.mgrp_ms)
            mgl_us = self._frac_ms_to_us(mg.mgl_ms)
            mgta_us = self._frac_ms_to_us(mg.mgta_ms)
            if period_us <= 0 or mgl_us <= 0:
                continue
            e_total = self._to_float_expr(
                mg_energy_map.get(mg.mgl_token, 0.0),
                f"ue_power_model.dl.measurement_gap_energy.{mg.mgl_token}",
                0.0,
            )
            p_gap = 0.0
            mgl_ms = float(mg.mgl_ms)
            if mgl_ms > 1e-12:
                p_gap = float(e_total) / mgl_ms

            start_us = Fraction(mg.gap_offset_slots * self.slot_length_us, 1) - mgta_us
            guard = 0
            while start_us < sim_end_us and guard < (self.num_slots * 4 + 1024):
                end_us = start_us + mgl_us
                if end_us > 0:
                    ev = MeasurementGapEvent(
                        mg_id=mg.mg_id,
                        start_us=start_us,
                        end_us=end_us,
                        mgl_token=mg.mgl_token,
                    )
                    self.mg_events.append(ev)

                    marker_slot = int(math.floor(float(max(Fraction(0, 1), start_us) / slot_us)))
                    if 0 <= marker_slot < self.num_slots:
                        self.mg_marker_slots.add(marker_slot)

                    s0 = int(math.floor(float(max(Fraction(0, 1), start_us) / slot_us)))
                    s1 = int(
                        math.ceil(
                            float(min(sim_end_us, end_us) / slot_us)
                        )
                    )
                    s0 = max(0, s0)
                    s1 = min(self.num_slots, s1)

                    for s in range(s0, s1):
                        ss = Fraction(s * self.slot_length_us, 1)
                        se = ss + slot_us
                        ov = max(Fraction(0, 1), min(se, end_us) - max(ss, start_us))
                        if ov <= 0:
                            continue
                        self.mg_slot_active[s] = True
                        if mg.mg_id not in self.mg_slot_cfg_ids[s]:
                            self.mg_slot_cfg_ids[s].append(mg.mg_id)
                        ov_ms = float(ov) / 1000.0
                        self.mg_slot_energy[s] += p_gap * ov_ms
                start_us += period_us
                guard += 1

        if self.slot_length_ms > 0.0:
            for s in range(self.num_slots):
                self.mg_slot_power[s] = self.mg_slot_energy[s] / self.slot_length_ms

    def _is_measurement_gap_slot(self, slot_idx: int) -> bool:
        if slot_idx < 0 or slot_idx >= self.num_slots:
            return False
        return bool(self.mg_slot_active[slot_idx])

    def _alloc_bsr_packet(self, report_bits: int) -> Optional[HarqPacket]:
        unit_id = self._new_harq_unit_id()
        proc_id = self._alloc_harq_process("UL", unit_id)
        if proc_id is None:
            return None
        self.packet_seq += 1
        return HarqPacket(
            packet_id=self.packet_seq,
            harq_unit_id=unit_id,
            harq_proc_id=proc_id,
            direction="UL",
            bits=0,
            flow_id="ul_bsr",
            ul_msg_type="BSR",
            bsr_report_bits=max(0, int(report_bits)),
            attempt=1,
            chunks=[],
        )

    def _alloc_dl_control_packet(self, ce_type: str) -> Optional[HarqPacket]:
        unit_id = self._new_harq_unit_id()
        proc_id = self._alloc_harq_process("DL", unit_id)
        if proc_id is None:
            return None
        self.packet_seq += 1
        return HarqPacket(
            packet_id=self.packet_seq,
            harq_unit_id=unit_id,
            harq_proc_id=proc_id,
            direction="DL",
            bits=0,
            flow_id="dl_mac_ce",
            attempt=1,
            chunks=[],
            dl_msg_type="DRX_MAC_CE_ONLY",
            drx_mac_ce_type=str(ce_type),
        )

    @staticmethod
    def _is_dl_user_packet(p: HarqPacket) -> bool:
        if p.direction != "DL":
            return False
        if str(p.dl_msg_type).upper() == "DRX_MAC_CE_ONLY":
            return False
        return bool(p.bits > 0 and p.chunks)

    def _has_pending_dl_user_payload(self, exclude_packet_id: Optional[int] = None) -> bool:
        if self.dl_queue_bits > 0:
            return True
        for pkt in self.dl_retx_wait:
            if exclude_packet_id is not None and pkt.packet_id == exclude_packet_id:
                continue
            if self._is_dl_user_packet(pkt):
                return True
        for _, pkt in self.scheduled_pdsch.items():
            if exclude_packet_id is not None and pkt.packet_id == exclude_packet_id:
                continue
            if self._is_dl_user_packet(pkt):
                return True
        return False

    def _is_gnb_ul_idle_known(self) -> bool:
        return self.ul_last_reported_bsr_bits is not None and int(self.ul_last_reported_bsr_bits) == 0

    def _can_send_drx_mac_ce_now(self, exclude_packet_id: Optional[int] = None) -> bool:
        if self.cdrx_cfg.mode != "CDRX":
            return False
        if self.drx_mac_ce_mode == "OFF":
            return False
        if (
            self.drx_mac_ce_once_per_cycle
            and int(self.drx_mac_ce_last_sent_cycle_seq) == int(self.drx_on_cycle_seq)
        ):
            return False
        if (
            self.drx_mac_ce_guard_mode == "WAIT_BSR_AFTER_ON_DURATION"
            and self.ul_scheduling_mode == "SR"
            and int(self.last_bsr_report_cycle_seq) != int(self.drx_on_cycle_seq)
        ):
            return False
        if self.drx_mac_ce_sent_for_idle_state:
            return False
        if not self._is_gnb_ul_idle_known():
            return False
        if self._has_pending_dl_user_payload(exclude_packet_id=exclude_packet_id):
            return False
        return True

    def _on_bsr_report_received(self, report_bits: int) -> None:
        self.ul_last_reported_bsr_bits = max(0, int(report_bits))
        self.last_bsr_report_cycle_seq = int(self.drx_on_cycle_seq)
        # Re-arm command opportunity when UL state changes.
        self.drx_mac_ce_sent_for_idle_state = False

    def _queue_drx_mac_ce_apply(self, tx_slot: int, ce_type: str) -> int:
        # Command takes effect after PDSCH reception + PDSCH processing time.
        apply_time_us = ((tx_slot + 1) * self.slot_length_us) + int(self.pdsch_decode_processing_us)
        apply_slot = int(math.ceil(apply_time_us / float(self.slot_length_us)))
        apply_slot = max(0, apply_slot)
        if apply_slot < self.num_slots:
            self.pending_drx_mac_ce_apply.setdefault(apply_slot, []).append(str(ce_type))
        return apply_slot

    def _apply_single_drx_mac_ce(self, slot_idx: int, ce_type: str) -> None:
        # Common behavior for DRX Command and Long DRX Command:
        # stop onDuration and inactivity.
        self.drx_on_expiry_slot = slot_idx - 1
        self.drx_inact_expiry_slot = slot_idx - 1
        self.cdrx_sleep_plan = None

        c = str(ce_type).upper()
        if c == "LONG_DRX_COMMAND":
            # Long DRX Command:
            # stop short cycle timer and use long cycle.
            self.drx_short_active = False
            self.drx_short_cycles_left = 0
            self.drx_short_accum_ms = None
            self.drx_short_next_start_slot = -1
            return

        # DRX Command:
        # if short DRX configured, restart/use short cycle; else use long cycle.
        if self.cdrx_cfg.short_cycle_ms is not None and self.cdrx_cfg.short_cycle_timer > 0:
            self._drx_enter_short_cycle(slot_idx)
        else:
            self.drx_short_active = False
            self.drx_short_cycles_left = 0
            self.drx_short_accum_ms = None
            self.drx_short_next_start_slot = -1

    def _apply_pending_drx_mac_ce(self, slot_idx: int, log: SlotLog) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return
        pending = self.pending_drx_mac_ce_apply.pop(slot_idx, [])
        if not pending:
            return
        for ce_type in pending:
            self._apply_single_drx_mac_ce(slot_idx, ce_type)
        merged = ",".join(pending)
        log.notes.append(f"Apply DRX MAC-CE at slot{slot_idx}: {merged}")

    def _get_spectral_eff(self, mcs: int, direction: str, table_id: int) -> float:
        table = MCS_SPECTRAL_EFF_TABLES.get(table_id)
        if table is None:
            raise SimulatorError(f"{direction} MCS table {table_id} is unsupported")
        if mcs not in table:
            valid_idx = sorted(table.keys())
            raise SimulatorError(
                f"{direction} MCS {mcs} is unsupported or reserved in table-{table_id}. "
                f"Supported indices: {valid_idx[0]}..{valid_idx[-1]} (except reserved values)."
            )
        return table[mcs]

    def _normalize_overhead(self, overhead_cfg: Dict) -> Dict[str, Dict[str, float]]:
        # overhead is interpreted as "usable data RE ratio" after excluding overhead.
        defaults = {
            "D": {"dl": 11.0 / 14.0, "ul": 0.0},
            "S": {"dl": 7.0 / 10.0, "ul": 0.0},
            "U": {"dl": 0.0, "ul": 12.0 / 14.0},
            "F": {"dl": 11.0 / 14.0, "ul": 12.0 / 14.0},
        }
        out: Dict[str, Dict[str, float]] = {k: dict(v) for k, v in defaults.items()}
        if not isinstance(overhead_cfg, dict):
            return out

        for slot_type, val in overhead_cfg.items():
            st = str(slot_type).upper()
            if st not in out:
                continue
            if isinstance(val, (int, float)):
                ratio = float(val)
                out[st]["dl"] = ratio
                out[st]["ul"] = ratio
            elif isinstance(val, dict):
                if "dl" in val:
                    out[st]["dl"] = float(val["dl"])
                if "ul" in val:
                    out[st]["ul"] = float(val["ul"])

        for st in out:
            for d in ("dl", "ul"):
                if out[st][d] < 0.0:
                    out[st][d] = 0.0
                if out[st][d] > 1.0:
                    out[st][d] = 1.0
        return out

    def _normalize_ue_power_values_dl(self, src: Any, base: Dict[str, Any]) -> Dict[str, Any]:
        b_pdcch = self._to_float_expr(base.get("pdcch_only", 100.0), "dl.base.pdcch_only", 100.0)
        b_pdcch_pdsch = self._to_float_expr(
            base.get("pdcch_pdsch", 300.0), "dl.base.pdcch_pdsch", 300.0
        )
        b_pdsch = self._to_float_expr(base.get("pdsch_only", 300.0), "dl.base.pdsch_only", 300.0)
        b_sleep_deep = self._to_float_expr(
            base.get("sleep_power", {}).get("DEEP", 1.0), "dl.base.sleep_power.DEEP", 1.0
        )
        b_sleep_light = self._to_float_expr(
            base.get("sleep_power", {}).get("LIGHT", 20.0), "dl.base.sleep_power.LIGHT", 20.0
        )
        b_sleep_micro = self._to_float_expr(
            base.get("sleep_power", {}).get("MICRO", 45.0), "dl.base.sleep_power.MICRO", 45.0
        )
        b_tr_deep_t = self._to_float_expr(
            base.get("sleep_transition", {}).get("DEEP", {}).get("time_ms", 20.0),
            "dl.base.sleep_transition.DEEP.time_ms",
            20.0,
        )
        b_tr_deep_e = self._to_float_expr(
            base.get("sleep_transition", {}).get("DEEP", {}).get("energy", 450.0),
            "dl.base.sleep_transition.DEEP.energy",
            450.0,
        )
        b_tr_light_t = self._to_float_expr(
            base.get("sleep_transition", {}).get("LIGHT", {}).get("time_ms", 6.0),
            "dl.base.sleep_transition.LIGHT.time_ms",
            6.0,
        )
        b_tr_light_e = self._to_float_expr(
            base.get("sleep_transition", {}).get("LIGHT", {}).get("energy", 100.0),
            "dl.base.sleep_transition.LIGHT.energy",
            100.0,
        )
        b_tr_micro_t = self._to_float_expr(
            base.get("sleep_transition", {}).get("MICRO", {}).get("time_ms", 0.0),
            "dl.base.sleep_transition.MICRO.time_ms",
            0.0,
        )
        b_tr_micro_e = self._to_float_expr(
            base.get("sleep_transition", {}).get("MICRO", {}).get("energy", 0.0),
            "dl.base.sleep_transition.MICRO.energy",
            0.0,
        )
        mg_energy_out: Dict[str, float] = {}
        mg_base = base.get("measurement_gap_energy", {})
        if not isinstance(mg_base, dict):
            mg_base = {}
        for frac_v, tok in MEAS_GAP_MGL_CANON.items():
            _ = frac_v
            mg_energy_out[tok] = self._to_float_expr(
                mg_base.get(tok, 0.0),
                f"dl.base.measurement_gap_energy.{tok}",
                0.0,
            )
        out = {
            "pdcch_only": b_pdcch,
            "pdcch_pdsch": b_pdcch_pdsch,
            "pdsch_only": b_pdsch,
            "sleep_power": {
                "DEEP": b_sleep_deep,
                "LIGHT": b_sleep_light,
                "MICRO": b_sleep_micro,
            },
            "sleep_transition": {
                "DEEP": {
                    "time_ms": b_tr_deep_t,
                    "energy": b_tr_deep_e,
                },
                "LIGHT": {
                    "time_ms": b_tr_light_t,
                    "energy": b_tr_light_e,
                },
                "MICRO": {
                    "time_ms": b_tr_micro_t,
                    "energy": b_tr_micro_e,
                },
            },
            "measurement_gap_energy": mg_energy_out,
        }
        if not isinstance(src, dict):
            return out

        if "pdcch_only" in src:
            out["pdcch_only"] = self._to_float_expr(src["pdcch_only"], "dl.pdcch_only", out["pdcch_only"])
        if "pdcch_pdsch" in src:
            out["pdcch_pdsch"] = self._to_float_expr(
                src["pdcch_pdsch"], "dl.pdcch_pdsch", out["pdcch_pdsch"]
            )
        if "pdsch_only" in src:
            out["pdsch_only"] = self._to_float_expr(src["pdsch_only"], "dl.pdsch_only", out["pdsch_only"])

        sleep_power_cfg = src.get("sleep_power")
        if isinstance(sleep_power_cfg, dict):
            for k in ("DEEP", "LIGHT", "MICRO"):
                if k.lower() in sleep_power_cfg:
                    out["sleep_power"][k] = self._to_float_expr(
                        sleep_power_cfg[k.lower()],
                        f"dl.sleep_power.{k}",
                        out["sleep_power"][k],
                    )
                elif k in sleep_power_cfg:
                    out["sleep_power"][k] = self._to_float_expr(
                        sleep_power_cfg[k],
                        f"dl.sleep_power.{k}",
                        out["sleep_power"][k],
                    )

        sleep_tr_cfg = src.get("sleep_transition")
        if isinstance(sleep_tr_cfg, dict):
            for k in ("DEEP", "LIGHT", "MICRO"):
                src_k = sleep_tr_cfg.get(k.lower(), sleep_tr_cfg.get(k))
                if isinstance(src_k, dict):
                    if "time_ms" in src_k:
                        out["sleep_transition"][k]["time_ms"] = self._to_float_expr(
                            src_k["time_ms"],
                            f"dl.sleep_transition.{k}.time_ms",
                            out["sleep_transition"][k]["time_ms"],
                        )
                    if "energy" in src_k:
                        out["sleep_transition"][k]["energy"] = self._to_float_expr(
                            src_k["energy"],
                            f"dl.sleep_transition.{k}.energy",
                            out["sleep_transition"][k]["energy"],
                        )
        mg_cfg = src.get("measurement_gap_energy")
        if isinstance(mg_cfg, dict):
            for k, v in mg_cfg.items():
                try:
                    frac_key = self._parse_ms_fraction_token(k, f"dl.measurement_gap_energy.{k}")
                except Exception:
                    self._warn_config(
                        f"dl.measurement_gap_energy key {k!r} is invalid; entry is ignored."
                    )
                    continue
                key = self._ms_fraction_to_token(frac_key)
                if key not in out["measurement_gap_energy"]:
                    nearest = self._nearest_fraction_enum(
                        frac_key,
                        MEAS_GAP_MGL_MS_ENUM,
                    )
                    key = self._ms_fraction_to_token(nearest)
                    self._warn_config(
                        f"dl.measurement_gap_energy.{k} is unsupported; "
                        f"using nearest {key}."
                    )
                out["measurement_gap_energy"][key] = self._to_float_expr(
                    v,
                    f"dl.measurement_gap_energy.{key}",
                    out["measurement_gap_energy"][key],
                )
        return out

    def _normalize_ue_power_values_ul(self, src: Any, base: Dict[str, Any]) -> Dict[str, Any]:
        out = {
            "tx_power_curve": [
                {
                    "dbm": self._to_float_expr(p.get("dbm"), "ul.base.tx_power_curve.dbm", 0.0),
                    "power": self._to_float_expr(p.get("power"), "ul.base.tx_power_curve.power", 0.0),
                }
                for p in base.get("tx_power_curve", [])
                if isinstance(p, dict) and ("dbm" in p) and ("power" in p)
            ]
        }
        if not isinstance(src, dict):
            return out

        curve_cfg = src.get("tx_power_curve")
        if isinstance(curve_cfg, list) and curve_cfg:
            parsed_curve = []
            for p in curve_cfg:
                if not isinstance(p, dict):
                    continue
                if "dbm" not in p or "power" not in p:
                    continue
                parsed_curve.append(
                    {
                        "dbm": self._to_float_expr(
                            p["dbm"],
                            "ul.tx_power_curve.dbm",
                            0.0,
                        ),
                        "power": self._to_float_expr(
                            p["power"],
                            "ul.tx_power_curve.power",
                            0.0,
                        ),
                    }
                )
            if parsed_curve:
                out["tx_power_curve"] = parsed_curve
        return out

    @staticmethod
    def _canonical_ue_power_selector_key(key: str) -> Optional[str]:
        k = str(key).strip().lower()
        mapping = {
            "duplex": "duplex_mode",
            "duplex_mode": "duplex_mode",
            "fr": "fr",
            "tx": "tx",
            "tx_count": "tx",
            "tx_layers": "tx",
            "rx": "rx",
            "rx_count": "rx",
            "rx_layers": "rx",
            "ue_max_dl_bandwidth_mhz": "ue_max_dl_bandwidth_mhz",
            "ue_max_dl_bw_mhz": "ue_max_dl_bandwidth_mhz",
            "max_dl_bandwidth_mhz": "ue_max_dl_bandwidth_mhz",
            "max_downlink_bandwidth_mhz": "ue_max_dl_bandwidth_mhz",
            "ue_max_ul_bandwidth_mhz": "ue_max_ul_bandwidth_mhz",
            "ue_max_ul_bw_mhz": "ue_max_ul_bandwidth_mhz",
            "max_ul_bandwidth_mhz": "ue_max_ul_bandwidth_mhz",
            "max_uplink_bandwidth_mhz": "ue_max_ul_bandwidth_mhz",
            "operating_dl_bandwidth_mhz": "operating_dl_bandwidth_mhz",
            "operating_dl_bw_mhz": "operating_dl_bandwidth_mhz",
            "dl_bandwidth_mhz": "operating_dl_bandwidth_mhz",
            "operating_ul_bandwidth_mhz": "operating_ul_bandwidth_mhz",
            "operating_ul_bw_mhz": "operating_ul_bandwidth_mhz",
            "ul_bandwidth_mhz": "operating_ul_bandwidth_mhz",
        }
        return mapping.get(k)

    @staticmethod
    def _is_wildcard_selector(v: Any) -> bool:
        if v is None:
            return True
        if isinstance(v, str):
            return str(v).strip().upper() in {"", "ANY", "*", "ALL"}
        return False

    def _selector_match(self, expected: Any, actual: Any, text_mode: bool) -> bool:
        if isinstance(expected, (list, tuple, set)):
            for item in expected:
                if self._selector_match(item, actual, text_mode):
                    return True
            return False
        if self._is_wildcard_selector(expected):
            return True
        if text_mode:
            return str(expected).strip().upper() == str(actual).strip().upper()
        try:
            return int(expected) == int(actual)
        except Exception:
            return False

    def _parse_ue_power_profile_entries(
        self, profiles_raw: Any, source_name: str
    ) -> List[Dict[str, Any]]:
        entries: List[Dict[str, Any]] = []
        if profiles_raw is None:
            return entries
        if not isinstance(profiles_raw, list):
            self._warn_config(f"{source_name} must be a list; ignoring it.")
            return entries
        for idx, item in enumerate(profiles_raw):
            if not isinstance(item, dict):
                continue
            pid = str(item.get("id", f"profile_{idx+1}")).strip() or f"profile_{idx+1}"
            selectors: Dict[str, Any] = {}

            match_block = item.get("match")
            selector_src = match_block if isinstance(match_block, dict) else item
            if isinstance(selector_src, dict):
                for k, v in selector_src.items():
                    ck = self._canonical_ue_power_selector_key(k)
                    if ck is not None:
                        selectors[ck] = v

            power_block = item.get("power", item)
            entries.append(
                {
                    "id": pid,
                    "selectors": selectors,
                    "power": power_block,
                }
            )
        return entries

    def _profile_matches_context(self, selectors: Dict[str, Any], ctx: Dict[str, Any]) -> bool:
        for key, actual in ctx.items():
            if key not in selectors:
                continue
            expected = selectors[key]
            text_mode = key in {"duplex_mode", "fr"}
            if not self._selector_match(expected, actual, text_mode):
                return False
        return True

    @staticmethod
    def _profile_specificity(selectors: Dict[str, Any], active_keys: Optional[set] = None) -> int:
        weights = {
            "duplex_mode": 3,
            "fr": 3,
            "tx": 4,
            "rx": 4,
            "ue_max_dl_bandwidth_mhz": 6,
            "ue_max_ul_bandwidth_mhz": 6,
            "operating_dl_bandwidth_mhz": 8,
            "operating_ul_bandwidth_mhz": 8,
        }
        score = 0
        for k, v in selectors.items():
            if k not in weights:
                continue
            if active_keys is not None and k not in active_keys:
                continue
            if NR5GSlotSimulator._is_wildcard_selector(v):
                continue
            score += weights[k]
        return score

    def _parse_ue_power_model(self, cfg: Any) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        src = cfg if isinstance(cfg, dict) else {}

        model_name = str(
            src.get("model", src.get("model_name", src.get("name", "3GPP_6GR")))
        ).strip() or "3GPP_6GR"
        model_key = model_name.upper()

        fr = str(src.get("fr", self.cfg.get("fr", "FR1"))).strip().upper()
        if fr not in {"FR1", "FR2", "FR3"}:
            self._warn_config(f"ue_power_model.fr={fr} is unsupported; using FR1.")
            fr = "FR1"

        def _read_int(keys: List[str], fallback: int) -> int:
            for k in keys:
                if k in src:
                    try:
                        return int(src.get(k))
                    except Exception:
                        break
            return int(fallback)

        ue_max_dl_bw = _read_int(
            [
                "ue_max_dl_bandwidth_mhz",
                "ue_max_dl_bw_mhz",
                "max_dl_bandwidth_mhz",
                "max_downlink_bandwidth_mhz",
            ],
            100,
        )
        ue_max_ul_bw = _read_int(
            [
                "ue_max_ul_bandwidth_mhz",
                "ue_max_ul_bw_mhz",
                "max_ul_bandwidth_mhz",
                "max_uplink_bandwidth_mhz",
            ],
            100,
        )
        if ue_max_dl_bw <= 0:
            self._warn_config(
                f"ue_power_model ue_max_dl_bandwidth_mhz={ue_max_dl_bw} is invalid; using 100."
            )
            ue_max_dl_bw = 100
        if ue_max_ul_bw <= 0:
            self._warn_config(
                f"ue_power_model ue_max_ul_bandwidth_mhz={ue_max_ul_bw} is invalid; using 100."
            )
            ue_max_ul_bw = 100
        if ue_max_dl_bw < self.dl_bandwidth_mhz:
            self._warn_config(
                "ue_power_model ue_max_dl_bandwidth_mhz is smaller than operating DL BW; "
                f"using {self.dl_bandwidth_mhz}."
            )
            ue_max_dl_bw = self.dl_bandwidth_mhz
        if ue_max_ul_bw < self.ul_bandwidth_mhz:
            self._warn_config(
                "ue_power_model ue_max_ul_bandwidth_mhz is smaller than operating UL BW; "
                f"using {self.ul_bandwidth_mhz}."
            )
            ue_max_ul_bw = self.ul_bandwidth_mhz

        tx = _read_int(["tx", "tx_count"], self.ul_layers)
        rx = _read_int(["rx", "rx_count"], self.dl_layers)
        if tx <= 0:
            self._warn_config(f"ue_power_model.tx={tx} is invalid; using UL layers.")
            tx = self.ul_layers
        if rx <= 0:
            self._warn_config(f"ue_power_model.rx={rx} is invalid; using DL layers.")
            rx = self.dl_layers
        pusch_tx = _read_int(
            ["pusch_tx", "pusch_tx_count", "pusch_tx_layers", "pusch_layers"],
            self.ul_layers,
        )
        pucch_tx = _read_int(
            ["pucch_tx", "pucch_tx_count", "pucch_tx_layers", "pucch_layers"],
            pusch_tx,
        )
        if pusch_tx <= 0:
            self._warn_config(
                f"ue_power_model.pusch_tx={pusch_tx} is invalid; using ul_layers={self.ul_layers}."
            )
            pusch_tx = self.ul_layers
        if pucch_tx <= 0:
            self._warn_config(
                f"ue_power_model.pucch_tx={pucch_tx} is invalid; using pusch_tx={pusch_tx}."
            )
            pucch_tx = pusch_tx

        ctx_common = {
            "duplex_mode": self.duplex_mode,
            "fr": fr,
            "tx": int(tx),
            "rx": int(rx),
        }
        ctx_dl = {
            **ctx_common,
            "ue_max_dl_bandwidth_mhz": int(ue_max_dl_bw),
            "ue_max_ul_bandwidth_mhz": int(ue_max_ul_bw),
            "operating_dl_bandwidth_mhz": int(self.dl_bandwidth_mhz),
            "operating_ul_bandwidth_mhz": int(self.ul_bandwidth_mhz),
        }
        ctx_ul = dict(ctx_dl)

        ul_match_mode_raw = str(
            src.get(
                "ul_profile_match_mode",
                src.get("ul_match_mode", ""),
            )
        ).strip().upper()
        if not ul_match_mode_raw:
            ignore_bw = self._cfg_bool(
                src.get(
                    "ul_profile_ignore_bandwidth",
                    src.get("ul_ignore_bandwidth_in_profile_match", False),
                ),
                default=True,
            )
            ul_match_mode = "IGNORE_BW" if ignore_bw else "SPECIFIC_BW"
        else:
            alias_map = {
                "FULL_CONTEXT": "SPECIFIC_BW",
                "FULL": "SPECIFIC_BW",
                "SPECIFIC_BW": "SPECIFIC_BW",
                "SPECIFIC_BANDWIDTH": "SPECIFIC_BW",
                "IGNORE_BW": "IGNORE_BW",
                "IGNORE_BANDWIDTH": "IGNORE_BW",
                "BANDWIDTH_INDEPENDENT": "IGNORE_BW",
                # Backward compatibility: old mode aliases map to IGNORE_BW.
                "TX_POWER_ONLY": "IGNORE_BW",
                "TXPOWER_ONLY": "IGNORE_BW",
            }
            ul_match_mode = alias_map.get(ul_match_mode_raw, "")
            if not ul_match_mode:
                self._warn_config(
                    f"ue_power_model.ul_profile_match_mode={ul_match_mode_raw} is unsupported; using IGNORE_BW."
                )
                ul_match_mode = "IGNORE_BW"

        if ul_match_mode == "IGNORE_BW":
            ctx_ul_match_base = {
                k: v
                for k, v in ctx_ul.items()
                if k
                not in {
                    "ue_max_dl_bandwidth_mhz",
                    "ue_max_ul_bandwidth_mhz",
                    "operating_dl_bandwidth_mhz",
                    "operating_ul_bandwidth_mhz",
                }
            }
        else:  # SPECIFIC_BW
            ctx_ul_match_base = dict(ctx_ul)
        ctx_ul_match_pusch = dict(ctx_ul_match_base)
        ctx_ul_match_pusch["tx"] = int(pusch_tx)
        ctx_ul_match_pucch = dict(ctx_ul_match_base)
        ctx_ul_match_pucch["tx"] = int(pucch_tx)

        builtin_profiles_dl: List[Dict[str, Any]] = []
        builtin_profiles_ul: List[Dict[str, Any]] = []
        if model_key == "3GPP_6GR":
            # DL built-ins are FR1, Rx=4 only. Tx / UE max UL BW are not selectors.
            builtin_profiles_dl.append(
                {
                    "id": "3GPP_6GR_DL100_RX4",
                    "selectors": {
                        "fr": "FR1",
                        "rx": 4,
                        "ue_max_dl_bandwidth_mhz": 100,
                        "operating_dl_bandwidth_mhz": 100,
                    },
                    "power": {
                        "pdcch_only": 100 * 1,
                        "pdcch_pdsch": 300 * 1,
                        "pdsch_only": 300 * 1,
                        "sleep_power": {
                            "DEEP": 1,
                            "LIGHT": 20 * 1,
                            "MICRO": 45 * 1,
                        },
                        "sleep_transition": {
                            "DEEP": {"time_ms": 20, "energy": 450},
                            "LIGHT": {"time_ms": 6, "energy": 100},
                            "MICRO": {"time_ms": 0, "energy": 0},
                        },
                    },
                }
            )
            # 200MHz DL (4Rx, UE max/op DL BW=200) profile from user requirement.
            builtin_profiles_dl.append(
                {
                    "id": "3GPP_6GR_DL200_RX4",
                    "selectors": {
                        "fr": "FR1",
                        "rx": 4,
                        "ue_max_dl_bandwidth_mhz": 200,
                        "operating_dl_bandwidth_mhz": 200,
                    },
                    "power": {
                        "pdcch_only": 100 * (1.6 + 0.3),
                        "pdcch_pdsch": 300 * (2.1 + 0.15),
                        "pdsch_only": 300 * 4.6,
                        "sleep_power": {
                            "DEEP": 1,
                            "LIGHT": 20 * 1,
                            "MICRO": 45 * (1.6 + 0.3),
                        },
                        "sleep_transition": {
                            "DEEP": {"time_ms": 20, "energy": 450},
                            "LIGHT": {"time_ms": 6, "energy": 100},
                            "MICRO": {"time_ms": 0, "energy": 0},
                        },
                    },
                }
            )
            # 400MHz DL (4Rx) profile with explicit multiplier-form values from user requirement.
            builtin_profiles_dl.append(
                {
                    "id": "3GPP_6GR_DL400_RX4",
                    "selectors": {
                        "fr": "FR1",
                        "rx": 4,
                        "ue_max_dl_bandwidth_mhz": 400,
                        "operating_dl_bandwidth_mhz": 400,
                    },
                    "power": {
                        "pdcch_only": 100 * 3.2,
                        "pdcch_pdsch": 300 * 4.6,
                        "pdsch_only": 300 * 4.6,
                        "sleep_power": {
                            "DEEP": 1,
                            "LIGHT": 20 * 1,
                            "MICRO": 45 * 3.2,
                        },
                        "sleep_transition": {
                            "DEEP": {"time_ms": 20, "energy": 450},
                            "LIGHT": {"time_ms": 6, "energy": 100},
                            "MICRO": {"time_ms": 0, "energy": 0},
                        },
                    },
                }
            )
            # UL built-in curves by Tx count.
            ul_builtin_selectors: Dict[str, Any]
            if ul_match_mode == "IGNORE_BW":
                # IGNORE_BW: BW-agnostic selection.
                ul_builtin_selectors = {"fr": fr}
            else:
                # SPECIFIC_BW: keep BW keys in selector context.
                ul_builtin_selectors = {
                    "fr": fr,
                    "ue_max_ul_bandwidth_mhz": int(ue_max_ul_bw),
                    "operating_ul_bandwidth_mhz": int(self.ul_bandwidth_mhz),
                }
            if fr != "FR1":
                self._warn_config(
                    "3GPP_6GR built-in UL tx_power_curve is FR1 reference values; "
                    f"currently reused for fr={fr}. Configure ue_power_model.ul_profiles for FR-specific curve."
                )
            builtin_profiles_ul.append(
                {
                    "id": "3GPP_6GR_UL_CURVE_TX2",
                    "selectors": {**ul_builtin_selectors, "tx": 2},
                    "power": {
                        "tx_power_curve": [
                            {"dbm": 0.0, "power": 250.0 * 1.4},
                            {"dbm": 10.0, "power": 340.0 * 1.4},
                            {"dbm": 15.0, "power": 410.0 * 1.4},
                            {"dbm": 20.0, "power": 560.0 * 1.4},
                            {"dbm": 23.0, "power": 700.0 * 1.4},
                            {"dbm": 26.0, "power": 1100.0 * 1.4},
                        ],
                    },
                }
            )
            builtin_profiles_ul.append(
                {
                    "id": "3GPP_6GR_UL_CURVE_TX1",
                    "selectors": {**ul_builtin_selectors, "tx": 1},
                    "power": {
                        "tx_power_curve": [
                            {"dbm": 0.0, "power": 250.0 * 1.0},
                            {"dbm": 10.0, "power": 340.0 * 1.0},
                            {"dbm": 15.0, "power": 410.0 * 1.0},
                            {"dbm": 20.0, "power": 560.0 * 1.0},
                            {"dbm": 23.0, "power": 700.0 * 1.0},
                            {"dbm": 26.0, "power": 1100.0 * 1.0},
                        ],
                    },
                }
            )
        else:
            self._warn_config(
                f"UE power model '{model_name}' has no built-in profiles; "
                "use ue_power_model.dl_profiles/ul_profiles (or profiles) in config."
            )

        legacy_profiles = self._parse_ue_power_profile_entries(
            src.get("profiles"), f"ue_power_model[{model_name}].profiles"
        )
        dl_profiles = self._parse_ue_power_profile_entries(
            src.get("dl_profiles"), f"ue_power_model[{model_name}].dl_profiles"
        )
        ul_profiles = self._parse_ue_power_profile_entries(
            src.get("ul_profiles"), f"ue_power_model[{model_name}].ul_profiles"
        )

        candidates_dl: List[Dict[str, Any]] = []
        candidates_dl.extend(builtin_profiles_dl)
        candidates_dl.extend(dl_profiles)
        candidates_dl.extend(legacy_profiles)
        candidates_ul: List[Dict[str, Any]] = []
        candidates_ul.extend(builtin_profiles_ul)
        candidates_ul.extend(ul_profiles)
        candidates_ul.extend(legacy_profiles)

        if not candidates_dl:
            raise SimulatorError(
                f"UE power model '{model_name}' has no available DL profile. "
                "Configure ue_power_model.dl_profiles (or profiles)."
            )
        if not candidates_ul:
            raise SimulatorError(
                f"UE power model '{model_name}' has no available UL profile. "
                "Configure ue_power_model.ul_profiles (or profiles)."
            )

        def _select_profile(
            cands: List[Dict[str, Any]],
            ctx_match: Dict[str, Any],
            warn_tag: str,
        ) -> Tuple[Dict[str, Any], bool]:
            selected_local: Optional[Dict[str, Any]] = None
            best_score_local = -1
            active_keys = set(ctx_match.keys())
            for cand in cands:
                selectors = cand.get("selectors", {})
                if not isinstance(selectors, dict):
                    selectors = {}
                if not self._profile_matches_context(selectors, ctx_match):
                    continue
                score = self._profile_specificity(selectors, active_keys=active_keys)
                if (selected_local is None) or (score > best_score_local):
                    selected_local = cand
                    best_score_local = score
            if selected_local is None:
                selected_local = cands[0]
                self._warn_config(
                    f"No UE {warn_tag} power profile matched context {ctx_match}; "
                    f"using profile '{selected_local.get('id', 'default')}'."
                )
                return selected_local, False
            return selected_local, True

        selected_dl, matched_dl = _select_profile(candidates_dl, ctx_dl, "DL")
        selected_ul_pusch, matched_ul_pusch = _select_profile(
            candidates_ul,
            ctx_ul_match_pusch,
            "UL(PUSCH)",
        )
        selected_ul_pucch, matched_ul_pucch = _select_profile(
            candidates_ul,
            ctx_ul_match_pucch,
            "UL(PUCCH)",
        )

        def _validate_dl_power_block(block: Any, pid: str) -> Dict[str, Any]:
            if not isinstance(block, dict):
                raise SimulatorError(f"DL profile '{pid}' power must be an object.")
            req_top = {"pdcch_only", "pdcch_pdsch", "pdsch_only", "sleep_power", "sleep_transition"}
            missing_top = sorted([k for k in req_top if k not in block])
            if missing_top:
                raise SimulatorError(
                    f"DL profile '{pid}' power is missing required fields: {', '.join(missing_top)}"
                )
            sp = block.get("sleep_power")
            st = block.get("sleep_transition")
            if not isinstance(sp, dict):
                raise SimulatorError(f"DL profile '{pid}' sleep_power must be an object.")
            if not isinstance(st, dict):
                raise SimulatorError(f"DL profile '{pid}' sleep_transition must be an object.")
            for k in ("DEEP", "LIGHT", "MICRO"):
                if (k not in sp) and (k.lower() not in sp):
                    raise SimulatorError(f"DL profile '{pid}' sleep_power missing '{k}'.")
                sk = st.get(k, st.get(k.lower()))
                if not isinstance(sk, dict):
                    raise SimulatorError(f"DL profile '{pid}' sleep_transition.{k} must be an object.")
                if ("time_ms" not in sk) or ("energy" not in sk):
                    raise SimulatorError(
                        f"DL profile '{pid}' sleep_transition.{k} must include time_ms and energy."
                    )
            return block

        def _validate_ul_power_block(block: Any, pid: str) -> Dict[str, Any]:
            if not isinstance(block, dict):
                raise SimulatorError(f"UL profile '{pid}' power must be an object.")
            curve = block.get("tx_power_curve")
            if not isinstance(curve, list) or (len(curve) == 0):
                raise SimulatorError(
                    f"UL profile '{pid}' power.tx_power_curve must be a non-empty list."
                )
            return block

        # Base from selected profiles.
        dl_pid = str(selected_dl.get("id", "dl_profile"))
        ul_pusch_pid = str(selected_ul_pusch.get("id", "ul_pusch_profile"))
        ul_pucch_pid = str(selected_ul_pucch.get("id", "ul_pucch_profile"))
        dl_power_block = _validate_dl_power_block(selected_dl.get("power", {}), dl_pid)
        ul_pusch_power_block = _validate_ul_power_block(
            selected_ul_pusch.get("power", {}),
            ul_pusch_pid,
        )
        ul_pucch_power_block = _validate_ul_power_block(
            selected_ul_pucch.get("power", {}),
            ul_pucch_pid,
        )
        selected_dl_power = self._normalize_ue_power_values_dl(dl_power_block, dl_power_block)
        selected_ul_pusch_power = self._normalize_ue_power_values_ul(
            ul_pusch_power_block,
            ul_pusch_power_block,
        )
        selected_ul_pucch_power = self._normalize_ue_power_values_ul(
            ul_pucch_power_block,
            ul_pucch_power_block,
        )

        # Top-level inline keys (legacy + new directional blocks).
        dl_inline_src: Dict[str, Any] = {}
        ul_inline_src: Dict[str, Any] = {}
        ul_pusch_inline_src: Dict[str, Any] = {}
        ul_pucch_inline_src: Dict[str, Any] = {}

        dl_block = src.get("dl_power", src.get("downlink_power"))
        if isinstance(dl_block, dict):
            dl_inline_src.update(dl_block)
        ul_block = src.get("ul_power", src.get("uplink_power"))
        if isinstance(ul_block, dict):
            ul_inline_src.update(ul_block)
        ul_pusch_block = src.get("ul_power_pusch", src.get("pusch_power"))
        if isinstance(ul_pusch_block, dict):
            ul_pusch_inline_src.update(ul_pusch_block)
        ul_pucch_block = src.get("ul_power_pucch", src.get("pucch_power"))
        if isinstance(ul_pucch_block, dict):
            ul_pucch_inline_src.update(ul_pucch_block)

        for k in (
            "pdcch_only",
            "pdcch_pdsch",
            "pdsch_only",
            "sleep_power",
            "sleep_transition",
            "measurement_gap_energy",
        ):
            if k in src:
                dl_inline_src[k] = src.get(k)
        if "tx_power_curve" in src:
            ul_inline_src["tx_power_curve"] = src.get("tx_power_curve")
        if "tx_power_curve_pusch" in src:
            ul_pusch_inline_src["tx_power_curve"] = src.get("tx_power_curve_pusch")
        if "tx_power_curve_pucch" in src:
            ul_pucch_inline_src["tx_power_curve"] = src.get("tx_power_curve_pucch")

        dl_inline_override = len(dl_inline_src) > 0
        ul_inline_override = (
            len(ul_inline_src) > 0
            or len(ul_pusch_inline_src) > 0
            or len(ul_pucch_inline_src) > 0
        )
        out_dl = self._normalize_ue_power_values_dl(dl_inline_src, selected_dl_power)
        # Base UL override applies to both PUSCH/PUCCH, then directional override is layered on top.
        ul_pusch_merged_src = dict(ul_inline_src)
        ul_pusch_merged_src.update(ul_pusch_inline_src)
        ul_pucch_merged_src = dict(ul_inline_src)
        ul_pucch_merged_src.update(ul_pucch_inline_src)
        out_ul_pusch = self._normalize_ue_power_values_ul(
            ul_pusch_merged_src,
            selected_ul_pusch_power,
        )
        out_ul_pucch = self._normalize_ue_power_values_ul(
            ul_pucch_merged_src,
            selected_ul_pucch_power,
        )

        out = {
            "dl": out_dl,
            # Backward-compatible UL key maps to PUSCH profile.
            "ul": out_ul_pusch,
            "ul_pusch": out_ul_pusch,
            "ul_pucch": out_ul_pucch,
            # Backward-compatible flat keys.
            "pdcch_only": float(out_dl["pdcch_only"]),
            "pdcch_pdsch": float(out_dl["pdcch_pdsch"]),
            "pdsch_only": float(out_dl["pdsch_only"]),
            "tx_power_curve": [
                {"dbm": float(p["dbm"]), "power": float(p["power"])}
                for p in out_ul_pusch.get("tx_power_curve", [])
                if isinstance(p, dict) and ("dbm" in p) and ("power" in p)
            ],
            "tx_power_curve_pusch": [
                {"dbm": float(p["dbm"]), "power": float(p["power"])}
                for p in out_ul_pusch.get("tx_power_curve", [])
                if isinstance(p, dict) and ("dbm" in p) and ("power" in p)
            ],
            "tx_power_curve_pucch": [
                {"dbm": float(p["dbm"]), "power": float(p["power"])}
                for p in out_ul_pucch.get("tx_power_curve", [])
                if isinstance(p, dict) and ("dbm" in p) and ("power" in p)
            ],
            "sleep_power": {
                "DEEP": float(out_dl.get("sleep_power", {}).get("DEEP", 1.0)),
                "LIGHT": float(out_dl.get("sleep_power", {}).get("LIGHT", 20.0)),
                "MICRO": float(out_dl.get("sleep_power", {}).get("MICRO", 45.0)),
            },
            "sleep_transition": {
                "DEEP": {
                    "time_ms": float(
                        out_dl.get("sleep_transition", {}).get("DEEP", {}).get("time_ms", 20.0)
                    ),
                    "energy": float(
                        out_dl.get("sleep_transition", {}).get("DEEP", {}).get("energy", 450.0)
                    ),
                },
                "LIGHT": {
                    "time_ms": float(
                        out_dl.get("sleep_transition", {}).get("LIGHT", {}).get("time_ms", 6.0)
                    ),
                    "energy": float(
                        out_dl.get("sleep_transition", {}).get("LIGHT", {}).get("energy", 100.0)
                    ),
                },
                "MICRO": {
                    "time_ms": float(
                        out_dl.get("sleep_transition", {}).get("MICRO", {}).get("time_ms", 0.0)
                    ),
                    "energy": float(
                        out_dl.get("sleep_transition", {}).get("MICRO", {}).get("energy", 0.0)
                    ),
                },
            },
            "measurement_gap_energy": {
                str(k): float(v)
                for k, v in out_dl.get("measurement_gap_energy", {}).items()
            },
        }

        meta = {
            "model": model_name,
            "profile_id": (
                f"DL:{selected_dl.get('id', 'default')}"
                f"/UL-PUSCH:{selected_ul_pusch.get('id', 'default')}"
                f"/UL-PUCCH:{selected_ul_pucch.get('id', 'default')}"
            ),
            "matched": bool(matched_dl and matched_ul_pusch and matched_ul_pucch),
            "inline_override": bool(dl_inline_override or ul_inline_override),
            "context": dict(ctx_dl),
            "dl_profile_id": str(selected_dl.get("id", "default")),
            # Backward-compatible UL id points to PUSCH profile.
            "ul_profile_id": str(selected_ul_pusch.get("id", "default")),
            "ul_pusch_profile_id": str(selected_ul_pusch.get("id", "default")),
            "ul_pucch_profile_id": str(selected_ul_pucch.get("id", "default")),
            "dl_matched": bool(matched_dl),
            # Backward-compatible UL matched points to PUSCH matched state.
            "ul_matched": bool(matched_ul_pusch),
            "ul_pusch_matched": bool(matched_ul_pusch),
            "ul_pucch_matched": bool(matched_ul_pucch),
            "dl_inline_override": bool(dl_inline_override),
            "ul_inline_override": bool(ul_inline_override),
            "context_dl": dict(ctx_dl),
            # Backward-compatible UL context points to PUSCH context.
            "context_ul": dict(ctx_ul_match_pusch),
            "context_ul_pusch": dict(ctx_ul_match_pusch),
            "context_ul_pucch": dict(ctx_ul_match_pucch),
            "ul_profile_match_mode": ul_match_mode,
            "tx": int(tx),
            "pusch_tx": int(pusch_tx),
            "pucch_tx": int(pucch_tx),
        }
        return out, meta

    @staticmethod
    def _dbm_to_linear(dbm: float) -> float:
        return 10.0 ** (dbm / 10.0)

    def _interpolate_consumption_for_tx_dbm(
        self,
        tx_dbm: float,
        curve: Optional[List[Dict[str, Any]]] = None,
    ) -> float:
        pts = self.tx_power_curve if curve is None else curve
        if not pts:
            return 0.0

        if tx_dbm <= float(pts[0]["dbm"]):
            return float(pts[0]["power"])
        if tx_dbm >= float(pts[-1]["dbm"]):
            return float(pts[-1]["power"])

        for i in range(len(pts) - 1):
            d1 = float(pts[i]["dbm"])
            d2 = float(pts[i + 1]["dbm"])
            if d1 <= tx_dbm <= d2:
                p1 = float(pts[i]["power"])
                p2 = float(pts[i + 1]["power"])
                x = self._dbm_to_linear(tx_dbm)
                x1 = self._dbm_to_linear(d1)
                x2 = self._dbm_to_linear(d2)
                if abs(x2 - x1) < 1e-12:
                    return p1
                alpha = (x - x1) / (x2 - x1)
                return p1 + alpha * (p2 - p1)
        return float(pts[-1]["power"])

    def _interpolate_consumption_for_tx_dbm_debug(
        self,
        tx_dbm: float,
        curve: Optional[List[Dict[str, Any]]] = None,
    ) -> Tuple[float, str]:
        pts = self.tx_power_curve if curve is None else curve
        if not pts:
            return 0.0, "tx_power_curve empty -> power=0"

        d0 = float(pts[0]["dbm"])
        p0 = float(pts[0]["power"])
        dN = float(pts[-1]["dbm"])
        pN = float(pts[-1]["power"])

        if tx_dbm <= d0:
            return p0, f"clamp_low: tx={tx_dbm:.3f}dBm <= {d0:.3f}dBm -> power={p0:.3f}"
        if tx_dbm >= dN:
            return pN, f"clamp_high: tx={tx_dbm:.3f}dBm >= {dN:.3f}dBm -> power={pN:.3f}"

        for i in range(len(pts) - 1):
            d1 = float(pts[i]["dbm"])
            d2 = float(pts[i + 1]["dbm"])
            if d1 <= tx_dbm <= d2:
                p1 = float(pts[i]["power"])
                p2 = float(pts[i + 1]["power"])
                x = self._dbm_to_linear(tx_dbm)
                x1 = self._dbm_to_linear(d1)
                x2 = self._dbm_to_linear(d2)
                if abs(x2 - x1) < 1e-12:
                    return p1, (
                        f"flat_segment: [{d1:.3f},{d2:.3f}]dBm with same linear x -> power={p1:.3f}"
                    )
                alpha = (x - x1) / (x2 - x1)
                power = p1 + alpha * (p2 - p1)
                dbg = (
                    f"interp_lin: d=[{d1:.3f},{d2:.3f}]dBm, p=[{p1:.3f},{p2:.3f}], "
                    f"x=10^(d/10): [{x1:.6f},{x2:.6f}], x={x:.6f}, alpha={alpha:.6f}"
                )
                return power, dbg

        return pN, "fallback_last_point"

    def _required_tx_dbm_for_rb(self, required_dbm_at_max_rb: float, rb_used: int) -> float:
        rb_used = max(1, int(rb_used))
        ratio = rb_used / float(self.ul_rb_count)
        tx_dbm = required_dbm_at_max_rb + 10.0 * math.log10(ratio)
        return min(tx_dbm, self.ue_max_tx_power_dbm)

    def _estimate_ul_required_rb(self, bits: int, slot_type: str) -> int:
        overhead = self.overhead_ratio.get(slot_type, {}).get("ul", 0.0)
        bits_per_rb = self.ul_layers * RE_PER_RB * self.ul_se * overhead
        if bits_per_rb <= 0.0:
            return self.ul_rb_count
        rb = int(math.ceil(bits / bits_per_rb))
        return max(1, min(self.ul_rb_count, rb))

    def _drx_ms_to_slots(self, ms: Fraction, allow_zero: bool = False) -> int:
        if ms <= 0:
            return 0
        us = self._frac_ms_to_us(ms)
        slots = self._ceil_frac_div_by_int(us, self.slot_length_us)
        min_slots = 0 if allow_zero else 1
        return max(min_slots, int(slots))

    def _drx_start_on_duration(self, slot_idx: int) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return
        self.drx_on_cycle_seq += 1
        dur_slots = self._drx_ms_to_slots(self.cdrx_cfg.on_duration_ms, allow_zero=False)
        if dur_slots <= 0:
            return
        new_expiry = slot_idx + dur_slots - 1
        self.drx_on_expiry_slot = max(self.drx_on_expiry_slot, new_expiry)
        if self.drx_short_active and self.drx_short_cycles_left > 0:
            self.drx_short_cycles_left -= 1
            if self.drx_short_cycles_left <= 0:
                self.drx_short_active = False
                self.drx_short_next_start_slot = -1
                self.drx_short_accum_ms = None

    def _drx_start_inactivity(self, slot_idx: int) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return
        dur_slots = self._drx_ms_to_slots(self.cdrx_cfg.inactivity_ms, allow_zero=True)
        if dur_slots <= 0:
            self.drx_inact_expiry_slot = slot_idx - 1
            return
        # Start from after DCI reception in current slot.
        # Keep full dur_slots for subsequent monitoring slots.
        self.drx_inact_expiry_slot = slot_idx + dur_slots

    def _drx_on_new_ndi_grant(self, slot_idx: int) -> None:
        self._drx_start_inactivity(slot_idx)

    def _drx_enter_short_cycle(self, next_slot_idx: int) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return
        if self.cdrx_cfg.short_cycle_ms is None or self.cdrx_cfg.short_cycle_timer <= 0:
            return
        self.drx_short_active = True
        self.drx_short_cycles_left = self.cdrx_cfg.short_cycle_timer
        anchor_ms = Fraction(next_slot_idx * self.slot_length_us, 1000)
        self.drx_short_accum_ms = anchor_ms + self.cdrx_cfg.short_cycle_ms
        # Find the first short-cycle on-duration at/after next_slot_idx.
        guard = 0
        while guard < 4096:
            on_ms = Fraction(self._fraction_floor(self.drx_short_accum_ms), 1) + self.cdrx_cfg.slot_offset_ms
            on_us = self._frac_ms_to_us(on_ms)
            slot = self._ceil_frac_div_by_int(on_us, self.slot_length_us)
            if slot >= next_slot_idx:
                self.drx_short_next_start_slot = int(slot)
                return
            self.drx_short_accum_ms += self.cdrx_cfg.short_cycle_ms
            guard += 1
        self.drx_short_next_start_slot = -1

    def _drx_advance_short_cycle(self, current_slot_idx: int) -> None:
        if (not self.drx_short_active) or self.cdrx_cfg.short_cycle_ms is None:
            self.drx_short_next_start_slot = -1
            return
        if self.drx_short_accum_ms is None:
            self.drx_short_next_start_slot = -1
            return
        self.drx_short_accum_ms += self.cdrx_cfg.short_cycle_ms
        guard = 0
        while guard < 4096:
            on_ms = Fraction(self._fraction_floor(self.drx_short_accum_ms), 1) + self.cdrx_cfg.slot_offset_ms
            on_us = self._frac_ms_to_us(on_ms)
            slot = self._ceil_frac_div_by_int(on_us, self.slot_length_us)
            if slot >= current_slot_idx + 1:
                self.drx_short_next_start_slot = int(slot)
                return
            self.drx_short_accum_ms += self.cdrx_cfg.short_cycle_ms
            guard += 1
        self.drx_short_next_start_slot = -1

    def _drx_retx_timer_any_running(self) -> bool:
        if any(v > 0 for v in self.drx_dl_retx.values()):
            return True
        if any(v > 0 for v in self.drx_ul_retx.values()):
            return True
        return False

    def _drx_rtt_max(self, direction: str) -> int:
        if direction == "DL":
            return max(self.drx_dl_rtt.values(), default=0)
        return max(self.drx_ul_rtt.values(), default=0)

    def _drx_retx_max(self, direction: str) -> int:
        if direction == "DL":
            return max(self.drx_dl_retx.values(), default=0)
        return max(self.drx_ul_retx.values(), default=0)

    def _drx_snapshot_harq_timer_maps(self, log: SlotLog) -> None:
        dl_rtt: Dict[int, int] = {}
        dl_retx: Dict[int, int] = {}
        ul_rtt: Dict[int, int] = {}
        ul_retx: Dict[int, int] = {}

        for hid in range(self.dl_harq_process_count):
            dl_rtt[hid] = max(0, int(self.drx_dl_rtt.get(hid, 0)))
            dl_retx[hid] = max(0, int(self.drx_dl_retx.get(hid, 0)))

        for hid in range(self.ul_harq_process_count):
            ul_rtt[hid] = max(0, int(self.drx_ul_rtt.get(hid, 0)))
            ul_retx[hid] = max(0, int(self.drx_ul_retx.get(hid, 0)))

        log.drx_rtt_dl_by_hid = dl_rtt
        log.drx_retx_dl_by_hid = dl_retx
        log.drx_rtt_ul_by_hid = ul_rtt
        log.drx_retx_ul_by_hid = ul_retx

    def _is_drx_active_slot(self, slot_idx: int) -> bool:
        if self.cdrx_cfg.mode != "CDRX":
            return True
        if slot_idx <= self.drx_on_expiry_slot:
            return True
        if slot_idx <= self.drx_inact_expiry_slot:
            return True
        if self._drx_retx_timer_any_running():
            return True
        # In this simulator's runtime CDRX sleep model, pending SR alone does not force
        # immediate full active-time monitoring; UE may remain in sleep and wake for next SR.
        # After SR transmission, while waiting for grant, keep DRX active.
        if self.ul_scheduling_mode == "SR" and self.ul_sr_waiting_grant:
            return True
        return False

    def _compute_pdcch_monitor_flag(self, slot_idx: int, log: SlotLog) -> bool:
        if bool(log.mg_active):
            return False
        # UE monitors PDCCH only on DL-control occasions.
        if not self._slot_has_dl_ctrl(self.slot_type(slot_idx)):
            return False
        # Always-on mode: monitor every DL-control occasion.
        if self.sleep_mode == "NO_CDRX":
            return True
        # CDRX mode: monitor only during DRX Active Time.
        if self.cdrx_cfg.mode == "CDRX":
            return bool(log.drx_active)
        # GENIE mode: we do not assume continuous blind monitoring.
        # Monitoring is backfilled only on slots where actual PDCCH is sent.
        return False

    def _drx_prepare_slot(self, slot_idx: int, log: SlotLog) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            log.drx_active = True
            log.drx_cycle_mode = "NO_CDRX"
            self._drx_snapshot_harq_timer_maps(log)
            return

        # Start on-duration at cycle boundaries.
        if self.drx_short_active:
            if slot_idx == self.drx_short_next_start_slot:
                self._drx_start_on_duration(slot_idx)
                if self.drx_short_active:
                    self._drx_advance_short_cycle(slot_idx)
        else:
            if slot_idx in self.drx_long_on_start_slot_set:
                self._drx_start_on_duration(slot_idx)

        # 38.321 uses "first symbol after ...": in this slot-based model,
        # materialize deferred timer starts at the beginning of the target slot.
        self._drx_activate_pending_timer_starts(slot_idx)

        log.drx_on_remain = max(0, self.drx_on_expiry_slot - slot_idx + 1)
        log.drx_inact_remain = max(0, self.drx_inact_expiry_slot - slot_idx + 1)
        log.drx_rtt_dl_remain = self._drx_rtt_max("DL")
        log.drx_rtt_ul_remain = self._drx_rtt_max("UL")
        log.drx_retx_dl_remain = self._drx_retx_max("DL")
        log.drx_retx_ul_remain = self._drx_retx_max("UL")
        log.drx_cycle_mode = "SHORT" if self.drx_short_active else "LONG"
        log.drx_active = self._is_drx_active_slot(slot_idx)
        self._drx_snapshot_harq_timer_maps(log)

    def _drx_activate_pending_timer_starts(self, slot_idx: int) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return

        dl_rtt_slots = int(self.cdrx_cfg.harq_rtt_dl_slots)
        ul_rtt_slots = int(self.cdrx_cfg.harq_rtt_ul_slots)
        dl_retx_slots = int(self.cdrx_cfg.retrans_dl_slots)
        ul_retx_slots = int(self.cdrx_cfg.retrans_ul_slots)

        for pid, start_slot in list(self.drx_dl_rtt_pending_start.items()):
            if slot_idx >= start_slot:
                if dl_rtt_slots > 0:
                    self.drx_dl_rtt[pid] = dl_rtt_slots
                self.drx_dl_rtt_pending_start.pop(pid, None)
        for pid, start_slot in list(self.drx_ul_rtt_pending_start.items()):
            if slot_idx >= start_slot:
                if ul_rtt_slots > 0:
                    self.drx_ul_rtt[pid] = ul_rtt_slots
                self.drx_ul_rtt_pending_start.pop(pid, None)
        for pid, start_slot in list(self.drx_dl_retx_pending_start.items()):
            if slot_idx >= start_slot:
                if dl_retx_slots > 0:
                    self.drx_dl_retx[pid] = dl_retx_slots
                self.drx_dl_retx_pending_start.pop(pid, None)
        for pid, start_slot in list(self.drx_ul_retx_pending_start.items()):
            if slot_idx >= start_slot:
                if ul_retx_slots > 0:
                    self.drx_ul_retx[pid] = ul_retx_slots
                self.drx_ul_retx_pending_start.pop(pid, None)

    def _drx_start_rtt_timer(
        self,
        p: HarqPacket,
        direction: str,
        start_slot: Optional[int] = None,
    ) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return
        pid = self._harq_timer_key(p)
        s = 0 if start_slot is None else int(max(0, start_slot))
        if direction == "DL":
            self.drx_dl_rtt.pop(pid, None)
            self.drx_dl_rtt_pending_start.pop(pid, None)
            if int(self.cdrx_cfg.harq_rtt_dl_slots) <= 0:
                return
            self.drx_dl_rtt_pending_start[pid] = s
        else:
            self.drx_ul_rtt.pop(pid, None)
            self.drx_ul_rtt_pending_start.pop(pid, None)
            if int(self.cdrx_cfg.harq_rtt_ul_slots) <= 0:
                return
            self.drx_ul_rtt_pending_start[pid] = s

    def _drx_start_retx_timer(
        self,
        packet_or_pid: Any,
        direction: str,
        start_slot: Optional[int] = None,
    ) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return
        if isinstance(packet_or_pid, HarqPacket):
            pid = self._harq_timer_key(packet_or_pid)
        else:
            pid = int(packet_or_pid)
        s = 0 if start_slot is None else int(max(0, start_slot))
        if direction == "DL":
            self.drx_dl_retx.pop(pid, None)
            self.drx_dl_retx_pending_start.pop(pid, None)
            if int(self.cdrx_cfg.retrans_dl_slots) <= 0:
                return
            self.drx_dl_retx_pending_start[pid] = s
        else:
            self.drx_ul_retx.pop(pid, None)
            self.drx_ul_retx_pending_start.pop(pid, None)
            if int(self.cdrx_cfg.retrans_ul_slots) <= 0:
                return
            self.drx_ul_retx_pending_start[pid] = s

    def _drx_rtt_running_or_pending(self, pid: int, direction: str) -> bool:
        if direction == "DL":
            return (self.drx_dl_rtt.get(pid, 0) > 0) or (pid in self.drx_dl_rtt_pending_start)
        return (self.drx_ul_rtt.get(pid, 0) > 0) or (pid in self.drx_ul_rtt_pending_start)

    def _drx_stop_retx_timer_on_pdcch_indication(self, p: HarqPacket, direction: str) -> None:
        # 38.321 5.7:
        # if PDCCH indicates DL/UL transmission, stop corresponding
        # drx-RetransmissionTimerDL/UL for that HARQ process.
        pid = self._harq_timer_key(p)
        if direction == "DL":
            self.drx_dl_retx.pop(pid, None)
            self.drx_dl_retx_pending_start.pop(pid, None)
            self.drx_dl_rtt_may_need_retx.discard(pid)
        else:
            self.drx_ul_retx.pop(pid, None)
            self.drx_ul_retx_pending_start.pop(pid, None)

    def _drx_mark_nack_for_retx(self, p: HarqPacket, direction: str, nack_slot: int) -> None:
        if direction == "DL":
            min_retx = self.min_harq_to_dci_retx_slots
            self.drx_dl_rtt_may_need_retx.add(self._harq_timer_key(p))
            self._drx_start_retx_timer(p, "DL", start_slot=nack_slot + 1)
            self._push_retx(p, nack_slot + min_retx, "DL")
            return

        min_retx = self.min_pusch_to_dci_retx_slots
        self._drx_start_retx_timer(p, "UL", start_slot=nack_slot + 1)
        self._push_retx(p, nack_slot + min_retx, "UL")

    def _drx_post_slot_update(self, slot_idx: int) -> None:
        if self.cdrx_cfg.mode != "CDRX":
            return

        # HARQ RTT countdown and delayed retx-arm.
        dl_expired: List[int] = []
        for pid in list(self.drx_dl_rtt.keys()):
            self.drx_dl_rtt[pid] = max(0, self.drx_dl_rtt[pid] - 1)
            if self.drx_dl_rtt[pid] <= 0:
                dl_expired.append(pid)
        for pid in dl_expired:
            self.drx_dl_rtt.pop(pid, None)
            self.drx_dl_rtt_may_need_retx.discard(pid)
            pending = self.drx_dl_pending_nack.pop(pid, None)
            if pending is not None:
                pkt, nack_slot = pending
                self._drx_start_retx_timer(pkt, "DL", start_slot=slot_idx + 1)
                ready = max(nack_slot + self.dl_min_retx, slot_idx + 1)
                self._push_retx(pkt, ready, "DL")

        ul_expired: List[int] = []
        for pid in list(self.drx_ul_rtt.keys()):
            self.drx_ul_rtt[pid] = max(0, self.drx_ul_rtt[pid] - 1)
            if self.drx_ul_rtt[pid] <= 0:
                ul_expired.append(pid)
        for pid in ul_expired:
            self.drx_ul_rtt.pop(pid, None)
            self._drx_start_retx_timer(pid, "UL", start_slot=slot_idx + 1)
            pending = self.drx_ul_pending_nack.pop(pid, None)
            if pending is not None:
                pkt, nack_slot = pending
                ready = max(nack_slot + self.ul_min_retx, slot_idx + 1)
                self._push_retx(pkt, ready, "UL")

        for pid in list(self.drx_dl_retx.keys()):
            self.drx_dl_retx[pid] = max(0, self.drx_dl_retx[pid] - 1)
            if self.drx_dl_retx[pid] <= 0:
                self.drx_dl_retx.pop(pid, None)
        for pid in list(self.drx_ul_retx.keys()):
            self.drx_ul_retx[pid] = max(0, self.drx_ul_retx[pid] - 1)
            if self.drx_ul_retx[pid] <= 0:
                self.drx_ul_retx.pop(pid, None)

        if (
            self.cdrx_cfg.short_cycle_ms is not None
            and self.cdrx_cfg.short_cycle_timer > 0
            and (slot_idx == self.drx_inact_expiry_slot)
            and (not self.drx_short_active)
        ):
            self._drx_enter_short_cycle(slot_idx + 1)

    def _compute_slot_active_state_power(self, slot_idx: int, log: SlotLog) -> Tuple[str, float]:
        st = self.slot_type(slot_idx)
        has_pdcch = bool(log.pdcch_events)
        has_pdcch_monitor = bool(log.pdcch_monitor)
        has_pdsch = bool(log.pdsch_event)
        has_pusch = bool(log.pusch_event)
        has_pucch = bool(log.pucch_events) and (not has_pusch)

        log.ue_tx_power_dbm = None
        log.ue_tx_rb = None
        log.ue_power_debug = ""

        if has_pusch:
            rb_used = self._estimate_ul_required_rb(log.pusch_bits, st)
            rb_ratio = rb_used / float(self.ul_rb_count)
            tx_dbm_raw = self.pusch_tx_required_dbm_at_max_rb + (10.0 * math.log10(rb_ratio))
            tx_dbm = min(tx_dbm_raw, self.ue_max_tx_power_dbm)
            pwr, interp_dbg = self._interpolate_consumption_for_tx_dbm_debug(
                tx_dbm,
                curve=self.tx_power_curve_pusch,
            )
            log.ue_tx_power_dbm = tx_dbm
            log.ue_tx_rb = rb_used
            if self.debug_power:
                ul_ov = self.overhead_ratio.get(st, {}).get("ul", 0.0)
                bits_per_rb = self.ul_layers * RE_PER_RB * self.ul_se * ul_ov
                clip_note = ""
                if tx_dbm_raw > self.ue_max_tx_power_dbm + 1e-12:
                    clip_note = (
                        f", clipped_by_ue_max({self.ue_max_tx_power_dbm:.3f}dBm)"
                    )
                log.ue_power_debug = (
                    f"PUSCH power={pwr:.3f} | bits={log.pusch_bits}b, rb={rb_used}/{self.ul_rb_count}, "
                    f"bits_per_rb={bits_per_rb:.3f}, ratio={rb_ratio:.6f}, "
                    f"tx_raw={tx_dbm_raw:.3f}dBm, tx_used={tx_dbm:.3f}dBm{clip_note}, "
                    f"curve=PUSCH(tx={self.ue_power_pusch_tx}), {interp_dbg}"
                )
            return "PUSCH", pwr

        if has_pucch:
            rb_used = 1
            rb_ratio = rb_used / float(self.ul_rb_count)
            tx_dbm_raw = self.pucch_tx_required_dbm_at_max_rb + (10.0 * math.log10(rb_ratio))
            tx_dbm = min(tx_dbm_raw, self.ue_max_tx_power_dbm)
            pwr, interp_dbg = self._interpolate_consumption_for_tx_dbm_debug(
                tx_dbm,
                curve=self.tx_power_curve_pucch,
            )
            log.ue_tx_power_dbm = tx_dbm
            log.ue_tx_rb = rb_used
            if self.debug_power:
                clip_note = ""
                if tx_dbm_raw > self.ue_max_tx_power_dbm + 1e-12:
                    clip_note = (
                        f", clipped_by_ue_max({self.ue_max_tx_power_dbm:.3f}dBm)"
                    )
                log.ue_power_debug = (
                    f"PUCCH power={pwr:.3f} | rb={rb_used}/{self.ul_rb_count}(fixed 1RB), "
                    f"ratio={rb_ratio:.6f}, tx_raw={tx_dbm_raw:.3f}dBm, "
                    f"tx_used={tx_dbm:.3f}dBm{clip_note}, "
                    f"curve=PUCCH(tx={self.ue_power_pucch_tx}), {interp_dbg}"
                )
            return "PUCCH", pwr

        if has_pdcch and has_pdsch:
            return "PDCCH+PDSCH", float(self.ue_power_model_dl["pdcch_pdsch"])
        if has_pdsch:
            return "PDSCH", float(self.ue_power_model_dl["pdsch_only"])
        if has_pdcch:
            return "PDCCH", float(self.ue_power_model_dl["pdcch_only"])
        if has_pdcch_monitor:
            return "PDCCH", float(self.ue_power_model_dl["pdcch_only"])
        return "IDLE", 0.0

    def _drx_timers_force_micro_sleep(self, log: SlotLog) -> bool:
        # CDRX sleep rule in this simulator:
        # - ON_DURATION / INACTIVITY / RETX timers always keep conservative MICRO.
        # - HARQ-RTT-DL keeps MICRO only when DL retransmission is still possible.
        #   (After ACK, RTT may still run per spec, but does not force MICRO.)
        # - HARQ-RTT-UL remains conservative because UE does not have explicit ACK/NACK.
        if int(log.drx_on_remain) > 0:
            return True
        if int(log.drx_inact_remain) > 0:
            return True
        if int(log.drx_retx_dl_remain) > 0:
            return True
        if int(log.drx_retx_ul_remain) > 0:
            return True
        if int(log.drx_rtt_ul_remain) > 0:
            return True
        if int(log.drx_rtt_dl_remain) > 0:
            for hid, remain in (log.drx_rtt_dl_by_hid or {}).items():
                if int(remain) <= 0:
                    continue
                if int(hid) in self.drx_dl_rtt_may_need_retx:
                    return True
        return False

    def _next_drx_on_start_slot_after(self, slot_idx: int) -> Optional[int]:
        if self.cdrx_cfg.mode != "CDRX":
            return None
        if self.drx_short_active and self.drx_short_next_start_slot > slot_idx:
            return int(self.drx_short_next_start_slot)
        idx = bisect_left(self.drx_long_on_start_slots, slot_idx + 1)
        if 0 <= idx < len(self.drx_long_on_start_slots):
            return int(self.drx_long_on_start_slots[idx])
        return None

    def _sleep_transition_total_us_for_mode(self, mode: str) -> int:
        m = str(mode).upper()
        t_ms = float(self.ue_power_model_dl["sleep_transition"].get(m, {}).get("time_ms", 0.0))
        return int(round(t_ms * 1000.0))

    def _sr_is_feasible_for_sleep_mode(
        self,
        start_slot: int,
        sr_slot: int,
        mode: str,
    ) -> bool:
        if sr_slot <= start_slot:
            return False
        dur_us = int((sr_slot - start_slot) * self.slot_length_us)
        tr_total_us = self._sleep_transition_total_us_for_mode(mode)
        stable_us = dur_us - tr_total_us
        # Must include an actual sleep interval (not transition-only) before waking.
        return stable_us >= int(self.slot_length_us)

    def _next_sr_tx_slot_after(
        self,
        slot_idx: int,
        preferred_mode: Optional[str] = None,
        require_sleep_feasible: bool = False,
    ) -> Optional[int]:
        if self.ul_scheduling_mode != "SR":
            return None
        idx = bisect_left(self.sr_opportunity_slots_sorted, max(0, int(slot_idx)))
        first_candidate: Optional[int] = None
        while idx < len(self.sr_opportunity_slots_sorted):
            s = int(self.sr_opportunity_slots_sorted[idx])
            if s >= self.num_slots:
                break
            if self._is_ul_data_ready_for_sr(s):
                if first_candidate is None:
                    first_candidate = s
                if not require_sleep_feasible:
                    return s
                if preferred_mode is not None and str(preferred_mode).strip():
                    mode = str(preferred_mode).upper()
                else:
                    dur_ms = max(0.0, (s - slot_idx) * self.slot_length_ms)
                    mode = str(self._select_sleep_plan(dur_ms, prefer_mode=None)["mode"]).upper()
                if self._sr_is_feasible_for_sleep_mode(slot_idx, s, mode):
                    return s
            idx += 1
        return None if require_sleep_feasible else first_candidate

    def _next_known_phy_activity_slot_after(self, slot_idx: int) -> Optional[int]:
        start = int(slot_idx) + 1
        best: Optional[int] = None

        for s in self.scheduled_pdsch.keys():
            si = int(s)
            if si < start or si >= self.num_slots:
                continue
            if best is None or si < best:
                best = si

        for s in self.scheduled_pusch.keys():
            si = int(s)
            if si < start or si >= self.num_slots:
                continue
            if best is None or si < best:
                best = si

        for s, fbs in self.scheduled_pucch.items():
            si = int(s)
            if si < start or si >= self.num_slots:
                continue
            if not fbs:
                continue
            if best is None or si < best:
                best = si

        return best

    def _compute_cdrx_sleep_deadline_slot(self, slot_idx: int) -> Tuple[int, str]:
        deadline = self.num_slots
        reason = "SIM_END"

        nxt_drx = self._next_drx_on_start_slot_after(slot_idx)
        if nxt_drx is not None:
            deadline = int(nxt_drx)
            reason = "DRX_ON"

        if self.ul_scheduling_mode == "SR" and self.ul_sr_pending and (not self.ul_sr_waiting_grant):
            preferred_mode = None
            plan = self.cdrx_sleep_plan
            if isinstance(plan, dict):
                ps = int(plan.get("start_slot", -1))
                pe = int(plan.get("end_slot", -1))
                if ps <= slot_idx < pe:
                    preferred_mode = str(plan.get("mode", "")).upper()
            nxt_sr = self._next_sr_tx_slot_after(
                slot_idx,
                preferred_mode=preferred_mode,
                require_sleep_feasible=True,
            )
            if nxt_sr is not None and int(nxt_sr) < deadline:
                deadline = int(nxt_sr)
                reason = "SR_TX"

        nxt_phy = self._next_known_phy_activity_slot_after(slot_idx)
        if nxt_phy is not None and int(nxt_phy) < deadline:
            deadline = int(nxt_phy)
            reason = "KNOWN_PHY_ACTIVITY"

        return int(deadline), reason

    def _build_cdrx_sleep_plan(
        self,
        start_slot: int,
        end_slot: int,
        reason: str,
        fixed_mode: Optional[str] = None,
    ) -> Dict[str, Any]:
        s_slot = max(0, int(start_slot))
        e_slot = max(s_slot, int(end_slot))
        duration_slots = max(0, e_slot - s_slot)
        duration_ms = duration_slots * self.slot_length_ms
        sleep_power = self.ue_power_model_dl["sleep_power"]
        sleep_tr = self.ue_power_model_dl["sleep_transition"]

        if fixed_mode is not None and str(fixed_mode).strip():
            mode = str(fixed_mode).upper()
            if mode not in {"DEEP", "LIGHT", "MICRO"}:
                mode = "MICRO"
            t_ms = float(sleep_tr.get(mode, {}).get("time_ms", 0.0))
            tr_energy = float(sleep_tr.get(mode, {}).get("energy", 0.0))
            stable_power = float(sleep_power.get(mode, sleep_power["MICRO"]))
        else:
            plan = self._select_sleep_plan(duration_ms, prefer_mode=None)
            mode = str(plan["mode"]).upper()
            t_ms = float(plan["transition_time_ms"])
            tr_energy = float(plan["transition_energy"])
            stable_power = float(
                sleep_power.get(mode, float(plan["sleep_power"]))
            )

        tr_power = 0.0
        if t_ms > 1e-12:
            tr_power = tr_energy / t_ms

        start_us = int(round(s_slot * self.slot_length_us))
        end_us = int(round(e_slot * self.slot_length_us))
        half_tr_us = int(round((t_ms * 1000.0) / 2.0))
        entry_end_us = start_us + half_tr_us
        exit_start_us = end_us - half_tr_us

        return {
            "start_slot": s_slot,
            "end_slot": e_slot,  # exclusive
            "reason": str(reason),
            "mode": mode,
            "entered_mode": False,
            "transition_time_ms": t_ms,
            "transition_state": f"{mode}_SLEEP_TRANSITION",
            "transition_power": tr_power,
            "stable_power": stable_power,
            "start_us": start_us,
            "end_us": end_us,
            "entry_end_us": entry_end_us,
            "exit_start_us": exit_start_us,
        }

    def _cdrx_sleep_state_for_slot(
        self, slot_idx: int, plan: Dict[str, Any]
    ) -> Tuple[str, float]:
        mode = str(plan.get("mode", "MICRO")).upper()
        t_ms = float(plan.get("transition_time_ms", 0.0))
        p_sleep = float(plan.get("stable_power", self.ue_power_model_dl["sleep_power"]["MICRO"]))
        if t_ms <= 1e-12:
            return mode, p_sleep

        ss = int(round(slot_idx * self.slot_length_us))
        se = int(round((slot_idx + 1) * self.slot_length_us))
        start_us = int(plan.get("start_us", ss))
        end_us = int(plan.get("end_us", se))
        entry_end_us = int(plan.get("entry_end_us", start_us))
        exit_start_us = int(plan.get("exit_start_us", end_us))

        overlap_transition = 0
        overlap_sleep = 0

        # Entry transition
        overlap_transition += max(0, min(se, entry_end_us) - max(ss, start_us))
        # Exit transition
        overlap_transition += max(0, min(se, end_us) - max(ss, exit_start_us))
        # Stable sleep
        overlap_sleep += max(0, min(se, exit_start_us) - max(ss, entry_end_us))

        if overlap_transition > overlap_sleep:
            return str(plan.get("transition_state", "MICRO_SLEEP_TRANSITION")), float(
                plan.get("transition_power", 0.0)
            )
        return mode, p_sleep

    def _cdrx_sleep_state_from_plan_if_covered(self, slot_idx: int) -> Optional[str]:
        if self.sleep_mode != "CDRX":
            return None
        plan = self.cdrx_sleep_plan
        if not isinstance(plan, dict):
            return None
        s = int(plan.get("start_slot", -1))
        e = int(plan.get("end_slot", -1))
        if not (s <= slot_idx < e):
            return None
        st, _ = self._cdrx_sleep_state_for_slot(slot_idx, plan)
        return str(st)

    def _apply_runtime_cdrx_sleep_power(self, slot_idx: int, log: SlotLog) -> None:
        state, pwr = self._compute_slot_active_state_power(slot_idx, log)
        log.ue_active_state = state
        log.ue_active_power = float(pwr)
        self.ue_slot_active_power[slot_idx] = float(pwr)

        if bool(log.mg_active):
            self.cdrx_sleep_plan = None
            mg_pwr = 0.0
            if 0 <= slot_idx < len(self.mg_slot_power):
                mg_pwr = float(self.mg_slot_power[slot_idx])
            log.ue_sleep_state = "MG"
            log.ue_power = mg_pwr
            self.ue_slot_sleep_state[slot_idx] = "MG"
            self.ue_slot_total_power[slot_idx] = mg_pwr
            return

        has_activity = bool(log.pdcch_events or log.pdsch_event or log.pusch_event or log.pucch_events)
        if state != "IDLE" or has_activity:
            self.cdrx_sleep_plan = None
            log.ue_sleep_state = "ACTIVE"
            log.ue_power = float(pwr)
            self.ue_slot_sleep_state[slot_idx] = "ACTIVE"
            self.ue_slot_total_power[slot_idx] = float(pwr)
            return

        micro_power = float(self.ue_power_model_dl["sleep_power"]["MICRO"])
        if self.ul_sr_waiting_grant:
            self.cdrx_sleep_plan = None
            log.ue_sleep_state = "MICRO"
            log.ue_power = micro_power
            self.ue_slot_sleep_state[slot_idx] = "MICRO"
            self.ue_slot_total_power[slot_idx] = micro_power
            return
        if self._drx_timers_force_micro_sleep(log):
            self.cdrx_sleep_plan = None
            log.ue_sleep_state = "MICRO"
            log.ue_power = micro_power
            self.ue_slot_sleep_state[slot_idx] = "MICRO"
            self.ue_slot_total_power[slot_idx] = micro_power
            return

        deadline_slot, reason = self._compute_cdrx_sleep_deadline_slot(slot_idx)
        if deadline_slot <= slot_idx:
            self.cdrx_sleep_plan = None
            log.ue_sleep_state = "MICRO"
            log.ue_power = micro_power
            self.ue_slot_sleep_state[slot_idx] = "MICRO"
            self.ue_slot_total_power[slot_idx] = micro_power
            return

        plan = self.cdrx_sleep_plan
        has_plan = isinstance(plan, dict)
        plan_start = int(plan.get("start_slot", -1)) if has_plan else -1
        plan_end = int(plan.get("end_slot", -1)) if has_plan else -1
        plan_covers_slot = bool(has_plan and (plan_start <= slot_idx < plan_end))
        needs_new = (not has_plan) or (plan_start > slot_idx) or (plan_end <= slot_idx)
        if needs_new:
            plan = self._build_cdrx_sleep_plan(slot_idx, deadline_slot, reason)
            self.cdrx_sleep_plan = plan
        elif plan_covers_slot:
            # After a sleep mode decision, UE cannot switch to another sleep mode
            # within wake-to-sleep transition, stable sleep, or sleep-to-wake transition.
            # Only wake-up timing (plan end) can be adjusted by DRX on-duration / SR.
            # Do not keep postponing wake-up target while time advances.
            # Once selected, keep current target unless a stricter earlier deadline appears.
            cur_reason = str(plan.get("reason", ""))
            target_end = int(plan_end)
            target_reason = cur_reason
            if int(deadline_slot) < int(plan_end):
                target_end = int(deadline_slot)
                target_reason = str(reason)

            if target_end != int(plan_end):
                preserved_mode = str(plan.get("mode", "MICRO")).upper()
                preserved_entered = bool(plan.get("entered_mode", False))
                new_end = max(slot_idx + 1, int(target_end))
                plan = self._build_cdrx_sleep_plan(
                    plan_start,
                    new_end,
                    target_reason,
                    fixed_mode=preserved_mode,
                )
                plan["entered_mode"] = preserved_entered
                self.cdrx_sleep_plan = plan

        sleep_state, slot_power = self._cdrx_sleep_state_for_slot(slot_idx, plan)
        if str(sleep_state).upper() == str(plan.get("mode", "")).upper():
            plan["entered_mode"] = True
        log.ue_sleep_state = str(sleep_state)
        log.ue_power = float(slot_power)
        self.ue_slot_sleep_state[slot_idx] = str(sleep_state).upper()
        self.ue_slot_total_power[slot_idx] = float(slot_power)

    def _select_sleep_plan(self, duration_ms: float, prefer_mode: Optional[str] = None) -> Dict:
        sleep_power = self.ue_power_model_dl["sleep_power"]
        sleep_tr = self.ue_power_model_dl["sleep_transition"]

        modes = ["DEEP", "LIGHT", "MICRO"]
        if prefer_mode is not None:
            pm = prefer_mode.upper()
            if pm in modes:
                modes = [pm, "MICRO"] if pm != "MICRO" else ["MICRO"]

        candidates = []
        for m in modes:
            t_ms = float(sleep_tr[m]["time_ms"])
            e_tr = float(sleep_tr[m]["energy"])
            p_sleep = float(sleep_power[m])
            if duration_ms + 1e-12 < t_ms:
                continue
            e_total = e_tr + p_sleep * max(0.0, (duration_ms - t_ms))
            candidates.append(
                {
                    "mode": m,
                    "transition_time_ms": t_ms,
                    "transition_energy": e_tr,
                    "sleep_power": p_sleep,
                    "energy": e_total,
                }
            )

        if not candidates:
            p_micro = float(sleep_power["MICRO"])
            return {
                "mode": "MICRO",
                "transition_time_ms": 0.0,
                "transition_energy": 0.0,
                "sleep_power": p_micro,
                "energy": p_micro * duration_ms,
            }
        candidates.sort(key=lambda x: x["energy"])
        return candidates[0]

    def compute_ue_power_profile(self) -> None:
        if len(self.logs) != self.num_slots:
            return

        slot_ms = self.slot_length_ms
        active_flags = [False for _ in range(self.num_slots)]

        for idx, log in enumerate(self.logs):
            state, pwr = self._compute_slot_active_state_power(idx, log)
            log.ue_active_state = state
            log.ue_active_power = pwr
            self.ue_slot_active_power[idx] = pwr
            if bool(log.mg_active):
                mg_pwr = float(self.mg_slot_power[idx]) if idx < len(self.mg_slot_power) else 0.0
                if self.sleep_mode != "CDRX":
                    self.ue_slot_total_power[idx] = mg_pwr
                    self.ue_slot_sleep_state[idx] = "MG"
                    log.ue_sleep_state = "MG"
                    log.ue_power = mg_pwr
                elif str(log.ue_sleep_state).upper() == "MG":
                    log.ue_power = mg_pwr
                active_flags[idx] = False
                continue
            if self.sleep_mode != "CDRX":
                self.ue_slot_total_power[idx] = pwr
                self.ue_slot_sleep_state[idx] = "ACTIVE"
                log.ue_sleep_state = "ACTIVE"
                log.ue_power = pwr
            elif str(log.ue_sleep_state).upper() == "ACTIVE":
                # Keep ACTIVE-slot power aligned with active-state power in CDRX mode.
                log.ue_power = float(pwr)
            has_activity = bool(
                log.pdcch_events or log.pdsch_event or log.pusch_event or log.pucch_events
            )
            # Any PHY activity must keep UE out of sleep state regardless of power profile value.
            if state != "IDLE" or has_activity:
                active_flags[idx] = True
        if self.sleep_mode == "CDRX":
            # Runtime CDRX sleep decisions are made slot-by-slot inside run().
            # Here we only normalize slot arrays from logs.
            for idx, log in enumerate(self.logs):
                if str(log.ue_sleep_state).upper() == "ACTIVE":
                    log.ue_power = float(log.ue_active_power)
                self.ue_slot_sleep_state[idx] = str(log.ue_sleep_state).upper()
                self.ue_slot_total_power[idx] = float(log.ue_power)
                self.ue_slot_active_power[idx] = float(log.ue_active_power)
        else:
            # Build idle intervals and assign sleep state (GENIE/NO_CDRX behavior).
            i = 0
            while i < self.num_slots:
                if active_flags[i] or bool(self.logs[i].mg_active):
                    i += 1
                    continue
                j = i
                while (
                    j + 1 < self.num_slots
                    and (not active_flags[j + 1])
                    and (not bool(self.logs[j + 1].mg_active))
                ):
                    j += 1

                duration_slots = j - i + 1
                duration_ms = duration_slots * slot_ms
                plan = self._select_sleep_plan(duration_ms, prefer_mode=None)

                self.ue_idle_energy += float(plan["energy"])
                mode = str(plan["mode"])
                t_ms = float(plan["transition_time_ms"])
                p_sleep = float(plan["sleep_power"])
                tr_avg_power = 0.0
                if t_ms > 1e-12:
                    tr_avg_power = float(plan["transition_energy"]) / t_ms

                interval_start_us = int(round(i * self.slot_length_us))
                interval_end_us = int(round((j + 1) * self.slot_length_us))
                half_tr_us = int(round((t_ms * 1000.0) / 2.0))
                entry_end_us = interval_start_us + half_tr_us
                exit_start_us = interval_end_us - half_tr_us

                for s in range(i, j + 1):
                    ss = int(round(s * self.slot_length_us))
                    se = int(round((s + 1) * self.slot_length_us))
                    overlap_transition = 0
                    overlap_sleep = 0

                    if t_ms > 0.0:
                        # Entry transition
                        overlap_transition += max(
                            0,
                            min(se, entry_end_us) - max(ss, interval_start_us),
                        )
                        # Exit transition
                        overlap_transition += max(
                            0,
                            min(se, interval_end_us) - max(ss, exit_start_us),
                        )
                        # Stable sleep
                        overlap_sleep += max(0, min(se, exit_start_us) - max(ss, entry_end_us))
                    else:
                        overlap_sleep = max(0, se - ss)

                    if overlap_transition > overlap_sleep:
                        sleep_state = "TRANSITION"
                        slot_power = tr_avg_power
                    else:
                        sleep_state = mode
                        slot_power = p_sleep

                    self.ue_slot_sleep_state[s] = sleep_state
                    self.ue_slot_total_power[s] = slot_power
                    self.logs[s].ue_sleep_state = sleep_state
                    self.logs[s].ue_power = slot_power

                i = j + 1

        # Final energy uses slot logs as the single source of truth.
        self.ue_active_energy = 0.0
        self.ue_idle_energy = 0.0
        for idx, log in enumerate(self.logs):
            self.ue_slot_sleep_state[idx] = str(log.ue_sleep_state).upper()
            self.ue_slot_total_power[idx] = float(log.ue_power)
            self.ue_slot_active_power[idx] = float(log.ue_active_power)
            self.ue_active_energy += float(log.ue_active_power) * slot_ms
            if str(log.ue_sleep_state).upper() != "ACTIVE":
                self.ue_idle_energy += float(log.ue_power) * slot_ms

        self.ue_total_energy = self.ue_active_energy + self.ue_idle_energy
        self.ue_avg_power = 0.0
        if self.simulation_time_ms > 0.0:
            self.ue_avg_power = self.ue_total_energy / self.simulation_time_ms

    def slot_type(self, slot_idx: int) -> str:
        if self.duplex_mode == "FDD":
            return "F"
        return self.tdd_pattern[slot_idx % len(self.tdd_pattern)]

    @staticmethod
    def _slot_has_dl_ctrl(slot_type: str) -> bool:
        return slot_type in {"D", "S", "F"}

    @staticmethod
    def _slot_has_dl_data(slot_type: str) -> bool:
        return slot_type in {"D", "S", "F"}

    @staticmethod
    def _slot_has_ul_data(slot_type: str) -> bool:
        return slot_type in {"U", "F"}

    @staticmethod
    def _slot_has_ul_ctrl(slot_type: str) -> bool:
        return slot_type in {"U", "F"}

    def _slot_tbs_bits(self, slot_type: str, direction: str) -> int:
        if direction == "DL":
            if not self._slot_has_dl_data(slot_type):
                return 0
            overhead = self.overhead_ratio.get(slot_type, {}).get("dl", 0.0)
            bits = self.dl_layers * RE_PER_RB * self.dl_rb_count * self.dl_se * overhead
        else:
            if not self._slot_has_ul_data(slot_type):
                return 0
            overhead = self.overhead_ratio.get(slot_type, {}).get("ul", 0.0)
            bits = self.ul_layers * RE_PER_RB * self.ul_rb_count * self.ul_se * overhead
        return max(0, int(math.floor(bits)))

    def _find_next_slot_for_data(
        self, start_slot: int, direction: str, required_bits: int
    ) -> Optional[int]:
        for s in range(start_slot, self.num_slots):
            if self._is_measurement_gap_slot(s):
                continue
            st = self.slot_type(s)
            if direction == "DL":
                if s in self.scheduled_pdsch:
                    continue
                if not self._slot_has_dl_data(st):
                    continue
            else:
                if s in self.scheduled_pusch:
                    continue
                if not self._slot_has_ul_data(st):
                    continue
            if self._slot_tbs_bits(st, direction) >= required_bits:
                return s
        return None

    def _find_next_slot_for_pucch(self, start_slot: int) -> Optional[int]:
        for s in range(start_slot, self.num_slots):
            if self._is_measurement_gap_slot(s):
                continue
            st = self.slot_type(s)
            if self._slot_has_ul_ctrl(st):
                return s
        return None

    def _find_next_slot_for_dl_ctrl(self, start_slot: int) -> Optional[int]:
        for s in range(max(0, start_slot), self.num_slots):
            if self._is_measurement_gap_slot(s):
                continue
            st = self.slot_type(s)
            if self._slot_has_dl_ctrl(st):
                return s
        return None

    def _should_defer_ul_grant_now(self, grant_slot: int, target_slot: int) -> bool:
        # Keep UL grant close to k2 boundary.
        # If a future DL-control slot exists before the latest allowed grant time,
        # defer and let that later slot issue the grant.
        latest_allowed = target_slot - self.k2
        if latest_allowed <= grant_slot:
            return False
        next_ctrl = self._find_next_slot_for_dl_ctrl(grant_slot + 1)
        return next_ctrl is not None and next_ctrl <= latest_allowed

    def _ul_has_inflight_control_or_data(self, slot_idx: int) -> bool:
        # UL pipeline already has context/grants in-flight:
        # no new SR should be triggered yet.
        if self.ul_sr_waiting_grant:
            return True
        for s in self.scheduled_pusch:
            if s >= slot_idx:
                return True
        if self.ul_retx_wait:
            return True
        return False

    def _nack(self, direction: str, attempt: int) -> bool:
        probs = self.dl_nack_prob if direction == "DL" else self.ul_nack_prob
        idx = min(max(0, attempt - 1), len(probs) - 1)
        return self.rng.random() < probs[idx]

    def _new_harq_unit_id(self) -> int:
        self.harq_unit_seq += 1
        return self.harq_unit_seq

    def _alloc_harq_process(self, direction: str, harq_unit_id: int) -> Optional[int]:
        if direction == "DL":
            count = int(self.dl_harq_process_count)
            owner = self.dl_harq_proc_owner
            start = int(self.dl_harq_next_proc)
        else:
            count = int(self.ul_harq_process_count)
            owner = self.ul_harq_proc_owner
            start = int(self.ul_harq_next_proc)

        for off in range(count):
            pid = (start + off) % count
            if pid not in owner:
                owner[pid] = int(harq_unit_id)
                if direction == "DL":
                    self.dl_harq_next_proc = (pid + 1) % count
                else:
                    self.ul_harq_next_proc = (pid + 1) % count
                return pid
        return None

    def _clear_drx_timers_for_harq_unit(self, p: HarqPacket) -> None:
        pid = self._harq_timer_key(p)
        if p.direction == "DL":
            self.drx_dl_rtt.pop(pid, None)
            self.drx_dl_rtt_pending_start.pop(pid, None)
            self.drx_dl_retx.pop(pid, None)
            self.drx_dl_retx_pending_start.pop(pid, None)
            self.drx_dl_pending_nack.pop(pid, None)
            self.drx_dl_rtt_may_need_retx.discard(pid)
        else:
            self.drx_ul_rtt.pop(pid, None)
            self.drx_ul_rtt_pending_start.pop(pid, None)
            self.drx_ul_retx.pop(pid, None)
            self.drx_ul_retx_pending_start.pop(pid, None)
            self.drx_ul_pending_nack.pop(pid, None)

    def _release_harq_process(self, p: HarqPacket) -> None:
        pid = p.harq_proc_id
        if pid is None:
            return
        uid = self._harq_unit_owner_key(p)
        if p.direction == "DL":
            if self.dl_harq_proc_owner.get(pid) == uid:
                self.dl_harq_proc_owner.pop(pid, None)
        else:
            if self.ul_harq_proc_owner.get(pid) == uid:
                self.ul_harq_proc_owner.pop(pid, None)

    def _finish_harq_unit(self, p: HarqPacket) -> None:
        self._clear_drx_timers_for_harq_unit(p)
        self._release_harq_process(p)

    @staticmethod
    def _harq_unit_owner_key(p: HarqPacket) -> int:
        if p.harq_unit_id is not None:
            return int(p.harq_unit_id)
        return int(p.packet_id)

    @staticmethod
    def _harq_timer_key(p: HarqPacket) -> int:
        if p.harq_proc_id is not None:
            return int(p.harq_proc_id)
        if p.harq_unit_id is not None:
            return int(p.harq_unit_id)
        return int(p.packet_id)

    @staticmethod
    def _dci_hid_tag(p: HarqPacket, direction: str) -> str:
        hid = "?" if p.harq_proc_id is None else str(int(p.harq_proc_id))
        return f"[{direction}-HID={hid}]"

    def _pop_oldest_ready_retx(self, direction: str, slot_idx: int) -> Optional[HarqPacket]:
        wait_q = self.dl_retx_wait if direction == "DL" else self.ul_retx_wait
        ready = [p for p in wait_q if p.ready_slot <= slot_idx]
        if not ready:
            return None
        ready.sort(key=lambda p: (p.ready_slot, p.packet_id))
        selected = ready[0]
        wait_q.remove(selected)
        return selected

    def _alloc_new_packet(self, direction: str, max_bits: int) -> Optional[HarqPacket]:
        # Do not consume/rotate HARQ process IDs when there is no payload to grant.
        # This keeps HARQ-ID progression tied to actual NEW transmissions.
        if direction == "DL":
            if self.dl_queue_bits <= 0:
                return None
        else:
            if self.ul_queue_bits <= 0:
                return None

        unit_id = self._new_harq_unit_id()
        proc_id = self._alloc_harq_process(direction, unit_id)
        if proc_id is None:
            return None

        def _release_reserved_proc() -> None:
            if direction == "DL":
                self.dl_harq_proc_owner.pop(proc_id, None)
            else:
                self.ul_harq_proc_owner.pop(proc_id, None)

        if direction == "DL":
            flow_id, bits, chunks = self._pull_bits_from_burst_queue("DL", max_bits)
        else:
            flow_id, bits, chunks = self._pull_bits_from_burst_queue("UL", max_bits)
        if bits <= 0:
            _release_reserved_proc()
            return None
        if not chunks:
            _release_reserved_proc()
            return None

        burst_id = chunks[0][0]
        tb_index = self.burst_next_tb_index.get(burst_id, 1)
        self.burst_next_tb_index[burst_id] = tb_index + 1
        bsr_report_bits = 0
        if direction == "UL" and self.ul_scheduling_mode == "SR":
            # SR mode: DATA PUSCH carries piggyback BSR with the remaining UL buffer
            # after this TB allocation.
            bsr_report_bits = max(0, int(self.ul_queue_bits))

        self.packet_seq += 1
        return HarqPacket(
            packet_id=self.packet_seq,
            harq_unit_id=unit_id,
            harq_proc_id=proc_id,
            direction=direction,
            bits=bits,
            flow_id=flow_id,
            bsr_report_bits=bsr_report_bits,
            attempt=1,
            chunks=chunks,
            burst_id=burst_id,
            tb_index=tb_index,
        )

    def _pull_bits_from_burst_queue(
        self, direction: str, max_bits: int
    ) -> Tuple[str, int, List[Tuple[int, int]]]:
        if direction == "DL":
            q = self.dl_burst_queue
            total_attr = "dl_queue_bits"
        else:
            q = self.ul_burst_queue
            total_attr = "ul_queue_bits"

        if max_bits <= 0:
            return "mixed", 0, []

        while q:
            bid = q[0]
            b = self.bursts[bid]
            remaining_assign = b.bits_total - b.bits_assigned
            if remaining_assign <= 0:
                q.popleft()
                continue
            use = min(remaining_assign, max_bits)
            b.bits_assigned += use
            if b.bits_assigned >= b.bits_total:
                q.popleft()

            current_total = getattr(self, total_attr)
            setattr(self, total_attr, max(0, current_total - use))
            return b.flow_id, use, [(bid, use)]

        return "mixed", 0, []

    def _push_retx(self, p: HarqPacket, ready_slot: int, direction: str) -> None:
        p.ready_slot = ready_slot
        if direction == "DL":
            self.dl_retx_wait.append(p)
            self.stats["dl_retx_count"] += 1
        else:
            self.ul_retx_wait.append(p)
            self.stats["ul_retx_count"] += 1

    def _earliest_pending_burst_arrival_us(self, direction: str) -> Optional[int]:
        q = self.dl_burst_queue if direction == "DL" else self.ul_burst_queue
        for bid in q:
            b = self.bursts.get(bid)
            if b is None:
                continue
            if b.bits_assigned < b.bits_total:
                return int(b.arrival_time_us)
        return None

    def _is_new_data_dci_ready(self, direction: str, slot_idx: int) -> bool:
        if self.min_data_to_dci_us <= 0:
            return True
        arr_us = self._earliest_pending_burst_arrival_us(direction)
        if arr_us is None:
            return False
        slot_start_us = slot_idx * self.slot_length_us
        return slot_start_us >= (arr_us + self.min_data_to_dci_us)

    def _is_ul_data_ready_for_sr(self, slot_idx: int) -> bool:
        if self.min_data_to_sr_us <= 0:
            return True
        arr_us = self._earliest_pending_burst_arrival_us("UL")
        if arr_us is None:
            return False
        slot_start_us = slot_idx * self.slot_length_us
        return slot_start_us >= (arr_us + self.min_data_to_sr_us)

    def _register_burst(
        self,
        direction: str,
        flow_id: str,
        arrival_time_us: int,
        bits: int,
    ) -> Burst:
        self.burst_seq += 1
        if direction == "DL":
            self.dl_burst_seq += 1
            burst_no = self.dl_burst_seq
        else:
            self.ul_burst_seq += 1
            burst_no = self.ul_burst_seq
        flow_key = (direction, flow_id)
        flow_burst_no = self.flow_burst_seq.get(flow_key, 0) + 1
        self.flow_burst_seq[flow_key] = flow_burst_no
        arrival_slot = max(0, min(self.num_slots - 1, arrival_time_us // self.slot_length_us))
        b = Burst(
            burst_id=self.burst_seq,
            burst_no=burst_no,
            flow_burst_no=flow_burst_no,
            direction=direction,
            flow_id=flow_id,
            arrival_time_us=arrival_time_us,
            arrival_slot=arrival_slot,
            bits_total=bits,
        )
        self.bursts[b.burst_id] = b
        self.burst_next_tb_index[b.burst_id] = 1
        if direction == "DL":
            self.dl_burst_queue.append(b.burst_id)
        else:
            self.ul_burst_queue.append(b.burst_id)
        return b

    def _finalize_packet_success(self, p: HarqPacket, success_slot: int) -> None:
        for bid, bits in p.chunks:
            b = self.bursts.get(bid)
            if b is None:
                continue
            b.bits_delivered += bits
            if b.last_success_slot is None or success_slot > b.last_success_slot:
                b.last_success_slot = success_slot

            if b.bits_delivered >= b.bits_total and b.completion_slot is None:
                done_slot = b.last_success_slot if b.last_success_slot is not None else success_slot
                decode_us = (
                    self.pdsch_decode_processing_us
                    if b.direction == "DL"
                    else self.pusch_decode_processing_us
                )
                completion_time_us = ((done_slot + 1) * self.slot_length_us) + int(decode_us)
                completion_slot = (max(1, completion_time_us) - 1) // self.slot_length_us
                completion_slot = max(done_slot, int(completion_slot))
                completion_slot = min(self.num_slots - 1, completion_slot)
                b.completion_slot = completion_slot
                b.completion_time_us = completion_time_us
                latency_us = max(0, completion_time_us - b.arrival_time_us)
                rec = BurstLatencyRecord(
                    burst_id=b.burst_id,
                    direction=b.direction,
                    flow_id=b.flow_id,
                    arrival_time_us=b.arrival_time_us,
                    completion_time_us=completion_time_us,
                    latency_us=latency_us,
                    arrival_slot=b.arrival_slot,
                    completion_slot=completion_slot,
                )
                if b.direction == "DL":
                    self.latency_records_dl.append(rec)
                    self.visual_links.append(
                        VisualLink(
                            src_slot=b.arrival_slot,
                            dst_slot=completion_slot,
                            src_track="ARR_DL",
                            dst_track="PDSCH",
                            kind="burst_latency_dl",
                            packet_id=b.burst_id,
                            is_retx=False,
                            src_time_us=b.arrival_time_us,
                            dst_time_us=completion_time_us,
                        )
                    )
                else:
                    self.latency_records_ul.append(rec)
                    self.visual_links.append(
                        VisualLink(
                            src_slot=b.arrival_slot,
                            dst_slot=completion_slot,
                            src_track="ARR_UL",
                            dst_track="PUSCH",
                            kind="burst_latency_ul",
                            packet_id=b.burst_id,
                            is_retx=False,
                            src_time_us=b.arrival_time_us,
                            dst_time_us=completion_time_us,
                        )
                    )

    def _finalize_packet_drop(self, p: HarqPacket) -> None:
        for bid, bits in p.chunks:
            b = self.bursts.get(bid)
            if b is None:
                continue
            b.bits_dropped += bits

    def _traffic_arrivals(self, slot_idx: int, log: SlotLog) -> None:
        slot_start_us = slot_idx * self.slot_length_us

        for f in self.dl_flows:
            while f.next_arrival_us <= slot_start_us:
                bits = f.bits_per_arrival()
                arr_time_us = f.next_arrival_us
                self.dl_queue_bits += bits
                self.drx_mac_ce_sent_for_idle_state = False
                self._register_burst("DL", f.flow_id, arr_time_us, bits)
                log.arrival_dl_bits += bits
                log.arrival_dl_flows.append(f"{f.flow_id}:{bits}b")
                f.advance_next_arrival()

        for f in self.ul_flows:
            while f.next_arrival_us <= slot_start_us:
                bits = f.bits_per_arrival()
                arr_time_us = f.next_arrival_us
                self.ul_queue_bits += bits
                self._register_burst("UL", f.flow_id, arr_time_us, bits)
                log.arrival_ul_bits += bits
                log.arrival_ul_flows.append(f"{f.flow_id}:{bits}b")
                f.advance_next_arrival()

        if self.ul_scheduling_mode == "SR":
            if (
                self.ul_queue_bits > 0
                and (not self.ul_grant_active)
                and (not self.ul_sr_waiting_grant)
                and (not self._ul_has_inflight_control_or_data(slot_idx))
            ):
                self.ul_sr_pending = True

    def _prepare_measurement_gap_slot(self, slot_idx: int, log: SlotLog) -> None:
        if not self._is_measurement_gap_slot(slot_idx):
            log.mg_active = False
            log.mg_ids = []
            return

        log.mg_active = True
        ids = self.mg_slot_cfg_ids[slot_idx] if 0 <= slot_idx < len(self.mg_slot_cfg_ids) else []
        log.mg_ids = list(ids)

        # MG rule: UE cannot TX/RX in gap. If any PHY operation was pre-placed on this slot,
        # push it to the next valid slot to minimize impact.
        pdsch_pkt = self.scheduled_pdsch.pop(slot_idx, None)
        if pdsch_pkt is not None:
            target = self._find_next_slot_for_data(slot_idx + 1, "DL", pdsch_pkt.bits)
            if target is None:
                self.dl_retx_wait.append(pdsch_pkt)
                log.notes.append(f"MG active: DL p{pdsch_pkt.packet_id} delayed(no slot)")
            else:
                self.scheduled_pdsch[target] = pdsch_pkt
                log.notes.append(
                    f"MG active: move DL p{pdsch_pkt.packet_id} slot{slot_idx}->slot{target}"
                )

        pusch_pkt = self.scheduled_pusch.pop(slot_idx, None)
        if pusch_pkt is not None:
            target = self._find_next_slot_for_data(slot_idx + 1, "UL", max(1, pusch_pkt.bits))
            if target is None:
                self.ul_retx_wait.append(pusch_pkt)
                log.notes.append(f"MG active: UL p{pusch_pkt.packet_id} delayed(no slot)")
            else:
                self.scheduled_pusch[target] = pusch_pkt
                log.notes.append(
                    f"MG active: move UL p{pusch_pkt.packet_id} slot{slot_idx}->slot{target}"
                )

        fbs = self.scheduled_pucch.pop(slot_idx, [])
        if fbs:
            next_fb = self._find_next_slot_for_pucch(slot_idx + 1)
            if next_fb is None:
                log.notes.append("MG active: PUCCH feedback dropped(no future UL ctrl slot)")
            else:
                self.scheduled_pucch.setdefault(next_fb, []).extend(fbs)
                log.notes.append(
                    f"MG active: move PUCCH feedback slot{slot_idx}->slot{next_fb}"
                )

    def _schedule_with_pdcch(self, slot_idx: int, log: SlotLog) -> None:
        if bool(log.mg_active):
            return
        st = self.slot_type(slot_idx)
        if not self._slot_has_dl_ctrl(st):
            return
        genie_free_sched = (self.sleep_mode == "GENIE") and (self.cdrx_cfg.mode != "CDRX")
        if (not genie_free_sched) and (not bool(log.pdcch_monitor)):
            if self.cdrx_cfg.mode == "CDRX" and (not bool(log.drx_active)):
                self.drx_skip_pdcch_slots += 1
                log.notes.append("DRX inactive: skip PDCCH monitoring")
            return
        if self.cdrx_cfg.mode == "CDRX" and (not self._is_drx_active_slot(slot_idx)):
            self.drx_skip_pdcch_slots += 1
            log.notes.append("DRX inactive: skip PDCCH monitoring")
            return

        dl_granted_pkt: Optional[HarqPacket] = None

        # DL: retransmission first, then new.
        dl_pkt = self._pop_oldest_ready_retx("DL", slot_idx)
        if dl_pkt is not None:
            target = self._find_next_slot_for_data(slot_idx + self.k0, "DL", dl_pkt.bits)
            if target is None:
                self.dl_retx_wait.append(dl_pkt)
                log.notes.append(f"DL retx p{dl_pkt.packet_id} delayed(no slot)")
            else:
                dl_pkt.last_grant_slot = slot_idx
                self.scheduled_pdsch[target] = dl_pkt
                dl_granted_pkt = dl_pkt
                self._drx_stop_retx_timer_on_pdcch_indication(dl_pkt, "DL")
                self.stats["dl_pdcch_count"] += 1
                log.pdcch_events.append(
                    f"DL RETX grant p{dl_pkt.packet_id} att{dl_pkt.attempt} "
                    f"{self._dci_hid_tag(dl_pkt, 'DL')} -> slot{target}"
                )
                self.visual_links.append(
                    VisualLink(
                        src_slot=slot_idx,
                        dst_slot=target,
                        src_track="PDCCH",
                        dst_track="PDSCH",
                        kind="pdcch_pdsch",
                        packet_id=dl_pkt.packet_id,
                        is_retx=True,
                    )
                )
                if dl_pkt.last_dl_nack_slot is not None:
                    self.visual_links.append(
                        VisualLink(
                            src_slot=dl_pkt.last_dl_nack_slot,
                            dst_slot=slot_idx,
                            src_track="PUCCH",
                            dst_track="PDCCH",
                            kind="dl_nack_to_pdcch",
                            packet_id=dl_pkt.packet_id,
                            is_retx=True,
                        )
                    )
                    dl_pkt.last_dl_nack_slot = None
        else:
            if self.dl_queue_bits > 0 and (not self._is_new_data_dci_ready("DL", slot_idx)):
                target = None
            else:
                target = self._find_next_slot_for_data(slot_idx + self.k0, "DL", 1)
            if target is not None:
                cap = self._slot_tbs_bits(self.slot_type(target), "DL")
                dl_new = self._alloc_new_packet("DL", cap)
                if dl_new is not None:
                    dl_new.last_grant_slot = slot_idx
                    self.scheduled_pdsch[target] = dl_new
                    dl_granted_pkt = dl_new
                    self._drx_stop_retx_timer_on_pdcch_indication(dl_new, "DL")
                    self._drx_on_new_ndi_grant(slot_idx)
                    self.stats["dl_pdcch_count"] += 1
                    log.pdcch_events.append(
                        f"DL NEW grant p{dl_new.packet_id}({dl_new.bits}b) "
                        f"{self._dci_hid_tag(dl_new, 'DL')} [DL-NDI] -> slot{target}"
                    )
                    self.visual_links.append(
                        VisualLink(
                            src_slot=slot_idx,
                            dst_slot=target,
                            src_track="PDCCH",
                            dst_track="PDSCH",
                            kind="pdcch_pdsch",
                            packet_id=dl_new.packet_id,
                            is_retx=False,
                        )
                    )
                elif self.dl_queue_bits > 0:
                    log.notes.append("DL NEW grant delayed(no free DL HARQ process)")

        # DRX Command / Long DRX Command MAC-CE handling.
        # Trigger when gNB sees no pending DL payload and last reported BSR is 0.
        ce_mode = self.drx_mac_ce_mode
        if ce_mode != "OFF":
            piggyback_done = False
            if dl_granted_pkt is not None:
                if (
                    int(dl_granted_pkt.attempt) == 1
                    and self._can_send_drx_mac_ce_now(exclude_packet_id=dl_granted_pkt.packet_id)
                    and (not self.drx_mac_ce_sent_for_idle_state)
                    and (dl_granted_pkt.drx_mac_ce_type is None)
                ):
                    dl_granted_pkt.drx_mac_ce_type = ce_mode
                    piggyback_done = True
                    self.drx_mac_ce_last_sent_cycle_seq = int(self.drx_on_cycle_seq)
                    self.drx_mac_ce_sent_for_idle_state = True
                    log.notes.append(
                        f"{ce_mode} piggyback scheduled on p{dl_granted_pkt.packet_id}"
                    )

            if (not piggyback_done) and self._can_send_drx_mac_ce_now():
                target = self._find_next_slot_for_data(slot_idx + self.k0, "DL", 0)
                if target is None:
                    log.notes.append(f"{ce_mode} standalone delayed(no DL slot)")
                else:
                    ctrl_pkt = self._alloc_dl_control_packet(ce_mode)
                    if ctrl_pkt is None:
                        log.notes.append(f"{ce_mode} standalone delayed(no free DL HARQ process)")
                    else:
                        ctrl_pkt.last_grant_slot = slot_idx
                        self.scheduled_pdsch[target] = ctrl_pkt
                        self._drx_stop_retx_timer_on_pdcch_indication(ctrl_pkt, "DL")
                        self._drx_on_new_ndi_grant(slot_idx)
                        self.stats["dl_pdcch_count"] += 1
                        self.drx_mac_ce_last_sent_cycle_seq = int(self.drx_on_cycle_seq)
                        self.drx_mac_ce_sent_for_idle_state = True
                        log.pdcch_events.append(
                            f"DL {ce_mode} MAC-CE grant p{ctrl_pkt.packet_id} "
                            f"{self._dci_hid_tag(ctrl_pkt, 'DL')} [DL-NDI] -> slot{target}"
                        )
                        self.visual_links.append(
                            VisualLink(
                                src_slot=slot_idx,
                                dst_slot=target,
                                src_track="PDCCH",
                                dst_track="PDSCH",
                                kind="pdcch_pdsch",
                                packet_id=ctrl_pkt.packet_id,
                                is_retx=False,
                            )
                        )

        if self.ul_scheduling_mode == "SR":
            self._schedule_ul_sr(slot_idx, log)
        else:
            self._schedule_ul_ideal(slot_idx, log)

    def _grant_ul_packet(
        self,
        slot_idx: int,
        target: int,
        pkt: HarqPacket,
        log: SlotLog,
        is_retx: bool,
        grant_label: str,
    ) -> None:
        pkt.last_grant_slot = slot_idx
        self.scheduled_pusch[target] = pkt
        self._drx_stop_retx_timer_on_pdcch_indication(pkt, "UL")
        if not is_retx:
            self._drx_on_new_ndi_grant(slot_idx)
        self.stats["ul_pdcch_count"] += 1
        log.pdcch_events.append(grant_label)
        self.visual_links.append(
            VisualLink(
                src_slot=slot_idx,
                dst_slot=target,
                src_track="PDCCH",
                dst_track="PUSCH",
                kind="pdcch_pusch",
                packet_id=pkt.packet_id,
                is_retx=is_retx,
            )
        )
        if is_retx and pkt.last_ul_nack_slot is not None:
            self.visual_links.append(
                VisualLink(
                    src_slot=pkt.last_ul_nack_slot,
                    dst_slot=slot_idx,
                    src_track="PUSCH",
                    dst_track="PDCCH",
                    kind="ul_nack_to_pdcch",
                    packet_id=pkt.packet_id,
                    is_retx=True,
                )
            )
            pkt.last_ul_nack_slot = None

    def _schedule_ul_ideal(self, slot_idx: int, log: SlotLog) -> None:
        # UL: retransmission first, then new.
        ul_pkt = self._pop_oldest_ready_retx("UL", slot_idx)
        if ul_pkt is not None:
            target = self._find_next_slot_for_data(slot_idx + self.k2, "UL", ul_pkt.bits)
            if target is None:
                self.ul_retx_wait.append(ul_pkt)
                log.notes.append(f"UL retx p{ul_pkt.packet_id} delayed(no slot)")
                return
            if self._should_defer_ul_grant_now(slot_idx, target):
                self.ul_retx_wait.append(ul_pkt)
                return
            self._grant_ul_packet(
                slot_idx,
                target,
                ul_pkt,
                log,
                is_retx=True,
                grant_label=(
                    f"UL RETX grant p{ul_pkt.packet_id} att{ul_pkt.attempt} "
                    f"{self._dci_hid_tag(ul_pkt, 'UL')} -> slot{target}"
                ),
            )
            return

        if self.ul_queue_bits > 0 and (not self._is_new_data_dci_ready("UL", slot_idx)):
            target = None
        else:
            target = self._find_next_slot_for_data(slot_idx + self.k2, "UL", 1)
        if target is None or self._should_defer_ul_grant_now(slot_idx, target):
            return
        cap = self._slot_tbs_bits(self.slot_type(target), "UL")
        ul_new = self._alloc_new_packet("UL", cap)
        if ul_new is None:
            if self.ul_queue_bits > 0:
                log.notes.append("UL NEW grant delayed(no free UL HARQ process)")
            return
        self._grant_ul_packet(
            slot_idx,
            target,
            ul_new,
            log,
            is_retx=False,
            grant_label=(
                f"UL NEW grant p{ul_new.packet_id}({ul_new.bits}b) "
                f"{self._dci_hid_tag(ul_new, 'UL')} [UL-NDI] -> slot{target}"
            ),
        )

    def _schedule_ul_sr(self, slot_idx: int, log: SlotLog) -> None:
        # UL retx always has highest priority.
        ul_pkt = self._pop_oldest_ready_retx("UL", slot_idx)
        if ul_pkt is not None:
            target = self._find_next_slot_for_data(slot_idx + self.k2, "UL", ul_pkt.bits)
            if target is None:
                self.ul_retx_wait.append(ul_pkt)
                log.notes.append(f"UL retx p{ul_pkt.packet_id} delayed(no slot)")
                return
            if self._should_defer_ul_grant_now(slot_idx, target):
                self.ul_retx_wait.append(ul_pkt)
                return
            self._grant_ul_packet(
                slot_idx,
                target,
                ul_pkt,
                log,
                is_retx=True,
                grant_label=(
                    f"UL RETX grant p{ul_pkt.packet_id} att{ul_pkt.attempt} "
                    f"{self._dci_hid_tag(ul_pkt, 'UL')} -> slot{target}"
                ),
            )
            return

        # 1) After SR, gNB grants BSR-only PUSCH.
        if self.ul_sr_waiting_grant and slot_idx >= self.ul_sr_earliest_ctrl_slot:
            target = self._find_next_slot_for_data(slot_idx + self.k2, "UL", 1)
            if target is not None and (not self._should_defer_ul_grant_now(slot_idx, target)):
                bsr_pkt = self._alloc_bsr_packet(self.ul_queue_bits)
                if bsr_pkt is None:
                    log.notes.append("UL BSR grant delayed(no free UL HARQ process)")
                    return
                self._grant_ul_packet(
                    slot_idx,
                    target,
                    bsr_pkt,
                    log,
                    is_retx=False,
                    grant_label=(
                        f"UL BSR grant p{bsr_pkt.packet_id}(report={bsr_pkt.bsr_report_bits}b) "
                        f"{self._dci_hid_tag(bsr_pkt, 'UL')} [UL-NDI] -> slot{target}"
                    ),
                )
                if self.ul_last_sr_slot_for_grant is not None:
                    self.visual_links.append(
                        VisualLink(
                            src_slot=self.ul_last_sr_slot_for_grant,
                            dst_slot=slot_idx,
                            src_track="PUCCH",
                            dst_track="PDCCH",
                            kind="sr_to_pdcch",
                            packet_id=bsr_pkt.packet_id,
                            is_retx=False,
                        )
                    )
                    self.ul_last_sr_slot_for_grant = None
                self.ul_sr_waiting_grant = False
            return

        # 2) During active grant cycle, keep granting UL data based on latest BSR.
        if self.ul_grant_active:
            if self.ul_queue_bits > 0 and (not self._is_new_data_dci_ready("UL", slot_idx)):
                target = None
            else:
                target = self._find_next_slot_for_data(slot_idx + self.k2, "UL", 1)
            if target is None or self._should_defer_ul_grant_now(slot_idx, target):
                return
            cap = self._slot_tbs_bits(self.slot_type(target), "UL")
            ul_new = self._alloc_new_packet("UL", cap)
            if ul_new is not None:
                self._grant_ul_packet(
                    slot_idx,
                    target,
                    ul_new,
                    log,
                    is_retx=False,
                    grant_label=(
                        f"UL DATA grant p{ul_new.packet_id}({ul_new.bits}b) "
                        f"{self._dci_hid_tag(ul_new, 'UL')} [UL-NDI] -> slot{target}"
                    ),
                )
                if self.ul_last_nonzero_bsr_slot is not None:
                    self.visual_links.append(
                        VisualLink(
                            src_slot=self.ul_last_nonzero_bsr_slot,
                            dst_slot=slot_idx,
                            src_track="PUSCH",
                            dst_track="PDCCH",
                            kind="bsr_to_pdcch",
                            packet_id=ul_new.packet_id,
                            is_retx=False,
                        )
                    )
            elif self.ul_queue_bits > 0:
                log.notes.append("UL DATA grant delayed(no free UL HARQ process)")

    def _process_sr(self, slot_idx: int, log: SlotLog) -> None:
        if bool(log.mg_active):
            return
        if self.ul_scheduling_mode != "SR":
            return
        if (
            self.ul_queue_bits > 0
            and (not self.ul_grant_active)
            and (not self.ul_sr_waiting_grant)
            and (not self._ul_has_inflight_control_or_data(slot_idx))
        ):
            self.ul_sr_pending = True
        if not self._slot_has_ul_ctrl(self.slot_type(slot_idx)):
            return
        if slot_idx not in self.sr_opportunity_slots:
            return
        if (
            self.ul_queue_bits > 0
            and (not self.ul_grant_active)
            and (not self.ul_sr_waiting_grant)
            and (not self._ul_has_inflight_control_or_data(slot_idx))
            and self.ul_sr_pending
            and self._is_ul_data_ready_for_sr(slot_idx)
        ):
            sleep_state = self._cdrx_sleep_state_from_plan_if_covered(slot_idx)
            if sleep_state is not None:
                log.notes.append(f"SR skipped: UE sleep state={sleep_state}")
                return
            self.ul_sr_pending = False
            self.ul_sr_waiting_grant = True
            self.ul_sr_earliest_ctrl_slot = slot_idx + self.min_sr_to_ul_grant_slots
            self.ul_last_sr_slot_for_grant = slot_idx
            self.sr_tx_slots.add(slot_idx)
            ids = self.sr_opportunity_by_slot.get(slot_idx, [])
            if ids:
                log.pucch_events.append(f"SR({','.join(ids)})")
            else:
                log.pucch_events.append("SR")

    def _process_harq_feedback(self, slot_idx: int, log: SlotLog) -> None:
        if bool(log.mg_active):
            return
        feedbacks = self.scheduled_pucch.pop(slot_idx, [])
        if not feedbacks:
            return
        for fb in feedbacks:
            p = fb.packet
            pid = self._harq_timer_key(p)
            nack = fb.nack
            # 38.321 5.7: for DL HARQ, drx-HARQ-RTT-TimerDL starts after HARQ feedback.
            self._drx_start_rtt_timer(p, "DL", start_slot=slot_idx + 1)
            if nack:
                self.drx_dl_rtt_may_need_retx.add(pid)
                if p.attempt < self.max_harq_tx:
                    p.attempt += 1
                    p.last_dl_nack_slot = slot_idx
                    before = len(self.drx_dl_pending_nack)
                    self._drx_mark_nack_for_retx(p, "DL", slot_idx)
                    log.pucch_events.append(
                        f"HARQ p{p.packet_id} NACK -> DL retx att{p.attempt}"
                    )
                    if len(self.drx_dl_pending_nack) > before:
                        log.notes.append(
                            f"DL p{p.packet_id}: wait HARQ-RTT expiry before retx window"
                        )
                else:
                    self.stats["dl_drop_bits"] += p.bits
                    self._finalize_packet_drop(p)
                    if p.drx_mac_ce_type is not None:
                        self.drx_mac_ce_sent_for_idle_state = False
                    self._finish_harq_unit(p)
                    log.pucch_events.append(
                        f"HARQ p{p.packet_id} NACK(drop, max_harq={self.max_harq_tx})"
                    )
            else:
                self.drx_dl_rtt_may_need_retx.discard(pid)
                # 38.321 5.7: on ACK, stop the corresponding DL retransmission timer.
                self.drx_dl_pending_nack.pop(pid, None)
                self.drx_dl_retx.pop(pid, None)
                self.drx_dl_retx_pending_start.pop(pid, None)
                # Keep DL HARQ-RTT timer running after HARQ feedback as defined in 38.321.
                # Only release HARQ process ownership here; do not clear RTT state.
                self._release_harq_process(p)
                log.pucch_events.append(f"HARQ p{p.packet_id} ACK")

    def _transmit_dl(self, slot_idx: int, log: SlotLog) -> None:
        if bool(log.mg_active):
            return
        p = self.scheduled_pdsch.pop(slot_idx, None)
        if p is None:
            return
        st = self.slot_type(slot_idx)
        if not self._slot_has_dl_data(st):
            log.notes.append(f"Invalid PDSCH slot for p{p.packet_id}")
            return
        p.first_tx_slot = slot_idx if p.first_tx_slot is None else p.first_tx_slot
        p.last_tx_slot = slot_idx
        self.stats["dl_tx_bits"] += p.bits
        retx_mark = " RETX" if p.attempt > 1 else ""
        cap = self._slot_tbs_bits(st, "DL")
        tb_str = f" TB{p.tb_index}" if p.tb_index is not None else ""
        if str(p.dl_msg_type).upper() == "DRX_MAC_CE_ONLY":
            log.pdsch_event = f"p{p.packet_id} DRX-MAC-CE att{p.attempt}{retx_mark}"
        else:
            log.pdsch_event = f"p{p.packet_id}{tb_str} {p.bits}/{cap}b att{p.attempt}{retx_mark}"
        log.pdsch_tb_index = p.tb_index
        log.pdsch_bits = p.bits
        # For graphic debug, TBS means actual payload carried in this slot.
        log.pdsch_tbs_bits = p.bits
        if p.drx_mac_ce_type is not None:
            log.pdsch_mac_ce = str(p.drx_mac_ce_type)

        # DL decode outcome is determined at PDSCH reception time.
        # This allows burst latency to end at PDSCH slot-end (without waiting for PUCCH).
        nack = self._nack("DL", p.attempt)
        if not nack:
            self.stats["dl_acked_bits"] += p.bits
            self._finalize_packet_success(p, slot_idx)
            if p.drx_mac_ce_type is not None:
                apply_slot = self._queue_drx_mac_ce_apply(slot_idx, p.drx_mac_ce_type)
                log.notes.append(
                    f"{p.drx_mac_ce_type} received on p{p.packet_id}, apply@slot{apply_slot}"
                )

        fb_slot = self._find_next_slot_for_pucch(slot_idx + self.k1)
        if fb_slot is None:
            if nack:
                log.notes.append(f"PUCCH not found for p{p.packet_id} NACK(simulation end)")
            else:
                log.notes.append(f"PUCCH not found for p{p.packet_id} ACK(simulation end)")
            return
        self.scheduled_pucch.setdefault(fb_slot, []).append(
            DlHarqFeedback(packet=p, nack=nack)
        )
        self.visual_links.append(
            VisualLink(
                src_slot=slot_idx,
                dst_slot=fb_slot,
                src_track="PDSCH",
                dst_track="PUCCH",
                kind="pdsch_to_pucch",
                packet_id=p.packet_id,
                is_retx=(p.attempt > 1),
            )
        )

    def _transmit_ul(self, slot_idx: int, log: SlotLog) -> None:
        if bool(log.mg_active):
            return
        p = self.scheduled_pusch.pop(slot_idx, None)
        if p is None:
            return
        st = self.slot_type(slot_idx)
        if not self._slot_has_ul_data(st):
            log.notes.append(f"Invalid PUSCH slot for p{p.packet_id}")
            return
        p.first_tx_slot = slot_idx if p.first_tx_slot is None else p.first_tx_slot
        p.last_tx_slot = slot_idx
        log.pusch_is_bsr_only = False
        if p.ul_msg_type == "BSR":
            # 38.321 5.7: UL HARQ-RTT starts also for BSR-only UL MAC PDU.
            self._drx_start_rtt_timer(p, "UL", start_slot=slot_idx + 1)
            reported = max(0, int(self.ul_queue_bits))
            p.bsr_report_bits = reported
            self._on_bsr_report_received(reported)
            log.pusch_event = f"p{p.packet_id} BSR={reported}b"
            log.pusch_tb_index = None
            log.pusch_bsr_bits = reported
            log.pusch_is_bsr_only = True
            # Keep at least 1b for visualization/power estimation in a PUSCH slot.
            log.pusch_bits = 1
            log.pusch_tbs_bits = 0
            if reported > 0:
                self.ul_grant_active = True
                self.ul_last_nonzero_bsr_slot = slot_idx
            else:
                self.ul_grant_active = False
                self.ul_last_nonzero_bsr_slot = None
                log.notes.append("UL grant stop (BSR=0)")
            self._release_harq_process(p)
            return

        self.stats["ul_tx_bits"] += p.bits
        retx_mark = " RETX" if p.attempt > 1 else ""
        cap = self._slot_tbs_bits(st, "UL")
        tb_str = f" TB{p.tb_index}" if p.tb_index is not None else ""
        if self.ul_scheduling_mode == "SR":
            reported_bsr = max(0, int(self.ul_queue_bits))
            p.bsr_report_bits = reported_bsr
            log.pusch_bsr_bits = reported_bsr
            log.pusch_event = (
                f"p{p.packet_id}{tb_str} {p.bits}/{cap}b att{p.attempt}{retx_mark} "
                f"BSR={log.pusch_bsr_bits}b"
            )
        else:
            log.pusch_event = f"p{p.packet_id}{tb_str} {p.bits}/{cap}b att{p.attempt}{retx_mark}"
        log.pusch_tb_index = p.tb_index
        log.pusch_bits = p.bits
        # For graphic debug, TBS means actual payload carried in this slot.
        log.pusch_tbs_bits = p.bits
        # 38.321 5.7: for UL HARQ, drx-HARQ-RTT-TimerUL starts after PUSCH transmission.
        self._drx_start_rtt_timer(p, "UL", start_slot=slot_idx + 1)

        nack = self._nack("UL", p.attempt)
        if nack:
            if p.attempt < self.max_harq_tx:
                p.attempt += 1
                p.last_ul_nack_slot = slot_idx
                before = len(self.drx_ul_pending_nack)
                self._drx_mark_nack_for_retx(p, "UL", slot_idx)
                log.notes.append(
                    f"UL p{p.packet_id} decode NACK -> retx att{p.attempt}"
                )
                if len(self.drx_ul_pending_nack) > before:
                    log.notes.append(
                        f"UL p{p.packet_id}: wait HARQ-RTT expiry before retx window"
                    )
            else:
                self.stats["ul_drop_bits"] += p.bits
                self._finalize_packet_drop(p)
                self._release_harq_process(p)
                log.notes.append(
                    f"UL p{p.packet_id} decode NACK(drop, max_harq={self.max_harq_tx})"
                )
        else:
            self.stats["ul_acked_bits"] += p.bits
            self._finalize_packet_success(p, slot_idx)
            self._release_harq_process(p)
            if self.ul_scheduling_mode == "SR":
                reported = max(0, int(p.bsr_report_bits))
                self._on_bsr_report_received(reported)
                if reported > 0:
                    self.ul_grant_active = True
                    self.ul_last_nonzero_bsr_slot = slot_idx
                else:
                    self.ul_grant_active = False
                    self.ul_last_nonzero_bsr_slot = None
                    log.notes.append("UL grant stop (BSR=0)")

    def run(self) -> None:
        if self.sleep_mode == "CDRX":
            self.cdrx_sleep_plan = None
        for slot_idx in range(self.num_slots):
            st = self.slot_type(slot_idx)
            log = SlotLog(
                slot=slot_idx,
                time_ms=slot_idx * self.slot_length_ms,
                slot_type=st,
            )

            self._traffic_arrivals(slot_idx, log)
            self._apply_pending_drx_mac_ce(slot_idx, log)
            self._drx_prepare_slot(slot_idx, log)
            self._prepare_measurement_gap_slot(slot_idx, log)
            self._process_harq_feedback(slot_idx, log)
            self._process_sr(slot_idx, log)
            if self.cdrx_cfg.mode == "CDRX":
                log.drx_active = self._is_drx_active_slot(slot_idx)
            log.pdcch_monitor = self._compute_pdcch_monitor_flag(slot_idx, log)
            self._schedule_with_pdcch(slot_idx, log)
            if self.sleep_mode == "GENIE":
                # In GENIE mode, monitor only when actual PDCCH exists in this slot.
                log.pdcch_monitor = bool(log.pdcch_events)
            self._transmit_dl(slot_idx, log)
            self._transmit_ul(slot_idx, log)
            if self.sleep_mode == "CDRX":
                self._apply_runtime_cdrx_sleep_power(slot_idx, log)
            self._drx_post_slot_update(slot_idx)

            self.logs.append(log)

    def _ul_mode_display_name(self) -> str:
        if self.ul_scheduling_mode == "GENIE":
            return "Genie Uplink"
        if self.sr_config_mode == "MANUAL":
            return "Manual SR"
        if self.sr_config_mode == "ALIGN_UL_FLOW":
            return "UL Flow Aligned SR"
        if self.sr_config_mode == "ALIGN_DRX":
            return "DRX Aligned SR"
        if self.sr_config_mode == "ALWAYS":
            return "Always SR"
        return f"SR({self.sr_config_mode})"

    def print_flow_profiles(self) -> None:
        print("=== Traffic Flow Profiles ===")
        print(
            f"slot_length={self.slot_length_ms}ms ({self.slot_length_us}us), "
            "fields: periodicity(periodicity_us or periodicity_fps), offset_us, data_rate_kbps"
        )
        if self.ul_scheduling_mode == "SR":
            print(
                f"UL scheduling mode={self._ul_mode_display_name()} "
                f"(SR config={self.sr_config_mode}, SR resources={len(self.sr_resources)})"
            )
        else:
            print(f"UL scheduling mode={self._ul_mode_display_name()}")

        print("DL Flows:")
        if not self.dl_flows:
            print("  (none)")
        else:
            for f in self.dl_flows:
                first_slot = int(math.ceil(f.offset_us / self.slot_length_us))
                print(
                    f"  - {f.flow_id}: periodicity_us={self._frac_to_str(Fraction(f.periodicity_us_num, f.periodicity_us_den), 'us')} "
                    f"(src={f.periodicity_src}), "
                    f"offset_us={f.offset_us}, data_rate_kbps={f.data_rate_kbps}, "
                    f"bits_per_arrival={f.bits_per_arrival()}b, first_arrival_slot={first_slot}"
                )

        print("UL Flows:")
        if not self.ul_flows:
            print("  (none)")
        else:
            for f in self.ul_flows:
                first_slot = int(math.ceil(f.offset_us / self.slot_length_us))
                print(
                    f"  - {f.flow_id}: periodicity_us={self._frac_to_str(Fraction(f.periodicity_us_num, f.periodicity_us_den), 'us')} "
                    f"(src={f.periodicity_src}), "
                    f"offset_us={f.offset_us}, data_rate_kbps={f.data_rate_kbps}, "
                    f"bits_per_arrival={f.bits_per_arrival()}b, first_arrival_slot={first_slot}"
                )
        print()

    def print_summary(self) -> None:
        print("=== Simulation Summary ===")
        print(f"Duplex: {self.duplex_mode}")
        if self.duplex_mode == "TDD":
            print(f"TDD Pattern: {self.tdd_pattern}")
        print(f"SCS: {self.scs_khz} kHz (slot={self.slot_length_ms} ms)")
        print(
            f"Bandwidth DL/UL: {self.dl_bandwidth_mhz}/{self.ul_bandwidth_mhz} MHz, "
            f"{self._rb_summary_text()}"
        )
        print(
            f"Simulation time: requested={self.requested_simulation_time_ms:.3f}ms, "
            f"effective={self.simulation_time_ms:.3f}ms ({self.num_slots} slots)"
        )
        print(
            f"MCS/Layers DL={self.dl_mcs}(table{self.dl_mcs_table})/{self.dl_layers}, "
            f"UL={self.ul_mcs}(table{self.ul_mcs_table})/{self.ul_layers}"
        )
        print(
            f"HARQ processes DL/UL={self.dl_harq_process_count}/{self.ul_harq_process_count} "
            "(fixed process IDs reused)"
        )
        print(
            f"k0={self.k0}, k1={self.k1}, k2={self.k2}, "
            f"min_harq_to_dci_retx_slots={self.min_harq_to_dci_retx_slots}, "
            f"min_pusch_to_dci_retx_slots={self.min_pusch_to_dci_retx_slots}"
        )
        print(
            "Timing extras: "
            f"SR->ULgrant_min={self.min_sr_to_ul_grant_slots}slot, "
            f"Data->DCI_min={self.min_data_to_dci_us}us, "
            f"Data->SR_min={self.min_data_to_sr_us}us"
        )
        print(
            "Decode processing: "
            f"PDSCH={self.pdsch_decode_processing_us}us "
            f"(cap{self.pdsch_processing_capability}, "
            f"mapping{self.pdsch_mapping_type}, "
            f"{self.pdsch_dmrs_additional_position}, "
            f"N1={float(self.pdsch_processing_n1_symbols):g}sym), "
            f"PUSCH={self.pusch_decode_processing_us}us"
        )
        if self.config_warnings:
            print("Configuration warnings:")
            for w in self.config_warnings:
                print(f"  - {w}")
        print(
            "Sleep mode: "
            f"{self.sleep_mode} "
            "(GENIE=post-run optimal sleep selection, "
            "CDRX=run with CDRX timing, "
            "NO_CDRX=always monitor PDCCH)"
        )
        print(
            f"CDRX mode: {self.cdrx_cfg.mode} "
            f"(cdrx_config_mode={self.cdrx_cfg.config_mode}, "
            f"on={self._frac_to_str(self.cdrx_cfg.on_duration_ms, 'ms')}, "
            f"inact={self._frac_to_str(self.cdrx_cfg.inactivity_ms, 'ms')}, "
            f"long={self._frac_to_str(self.cdrx_cfg.long_cycle_ms, 'ms')}, "
            f"start={self._frac_to_str(self.cdrx_cfg.start_offset_ms, 'ms')}, "
            f"slotOfs={self._frac_to_str(self.cdrx_cfg.slot_offset_ms, 'ms')})"
        )
        if self.cdrx_cfg.short_cycle_ms is not None and self.cdrx_cfg.short_cycle_timer > 0:
            print(
                f"  shortDRX: cycle={self._frac_to_str(self.cdrx_cfg.short_cycle_ms, 'ms')} "
                f"timer={self.cdrx_cfg.short_cycle_timer}"
            )
        print(
            f"  HARQ-RTT DL/UL={self.cdrx_cfg.harq_rtt_dl_symbols}/{self.cdrx_cfg.harq_rtt_ul_symbols} symbols "
            f"(~{self.cdrx_cfg.harq_rtt_dl_slots}/{self.cdrx_cfg.harq_rtt_ul_slots} slots), "
            f"RetxTimer DL/UL=sl{self.cdrx_cfg.retrans_dl_slots}/sl{self.cdrx_cfg.retrans_ul_slots}"
        )
        print(
            f"  DRX MAC-CE command mode: {self.drx_mac_ce_mode} "
            f"(guard={self.drx_mac_ce_guard_mode}, "
            f"once_per_cycle={self.drx_mac_ce_once_per_cycle})"
        )
        print(f"UL scheduling mode: {self._ul_mode_display_name()} ({self.ul_scheduling_mode})")
        if self.ul_scheduling_mode == "SR":
            print(f"SR config mode: {self.sr_config_mode}")
            if self.sr_config_mode == "ALWAYS":
                print("SR resources: (ALWAYS mode, every UL slot)")
            elif self.sr_config_mode == "ALIGN_DRX":
                print("SR resources: (DRX aligned mode)")
            elif not self.sr_resources:
                print("SR resources: (none)")
            else:
                print("SR resources:")
                for r in self.sr_resources:
                    print(
                        f"  - {r.sr_id}: periodicity_us={self._frac_to_str(Fraction(r.periodicity_us_num, r.periodicity_us_den), 'us')}, "
                        f"offset_us={r.offset_us}"
                    )
            print(f"SR opportunities in window: {len(self.sr_opportunity_slots)}")
        if self.measurement_gaps:
            mg_slots = sum(1 for v in self.mg_slot_active if v)
            print(
                f"Measurement Gaps: {len(self.measurement_gaps)} config(s), "
                f"active_slots={mg_slots}"
            )
            for mg in self.measurement_gaps:
                print(
                    f"  - {mg.mg_id}: gapOffset={mg.gap_offset_slots}, "
                    f"mgl={self._ms_fraction_to_token(mg.mgl_ms)}, "
                    f"mgrp={self._ms_fraction_to_token(mg.mgrp_ms)}, "
                    f"mgta={self._ms_fraction_to_token(mg.mgta_ms)}"
                )
        else:
            print("Measurement Gaps: OFF")
        if self.cdrx_cfg.mode == "CDRX":
            print(f"PDCCH skipped by DRX inactive slots: {self.drx_skip_pdcch_slots}")
        print(
            f"UE Tx power cfg: max={self.ue_max_tx_power_dbm}dBm, "
            f"PUSCH@maxRB={self.pusch_tx_required_dbm_at_max_rb}dBm, "
            f"PUCCH@maxRB={self.pucch_tx_required_dbm_at_max_rb}dBm"
        )
        dl_ctx = self.ue_power_profile_context_dl
        ul_ctx = self.ue_power_profile_context_ul
        print(
            "UE power profile: "
            f"model={self.ue_power_model_name}, "
            f"DL={self.ue_power_dl_profile_id}({'YES' if self.ue_power_dl_profile_matched else 'NO'}), "
            f"UL-PUSCH={self.ue_power_ul_pusch_profile_id}({'YES' if self.ue_power_ul_pusch_profile_matched else 'NO'}), "
            f"UL-PUCCH={self.ue_power_ul_pucch_profile_id}({'YES' if self.ue_power_ul_pucch_profile_matched else 'NO'}), "
            f"UL-match={self.ue_power_ul_profile_match_mode}"
        )
        print(
            "  DL ctx: "
            f"duplex={dl_ctx.get('duplex_mode', self.duplex_mode)}, "
            f"fr={dl_ctx.get('fr', 'FR1')}, "
            f"Rx/Tx={dl_ctx.get('rx', self.dl_layers)}/{dl_ctx.get('tx', self.ul_layers)}, "
            f"UEmaxBW_DL/UL={dl_ctx.get('ue_max_dl_bandwidth_mhz', 0)}/"
            f"{dl_ctx.get('ue_max_ul_bandwidth_mhz', 0)}MHz, "
            f"OpBW_DL/UL={dl_ctx.get('operating_dl_bandwidth_mhz', self.dl_bandwidth_mhz)}/"
            f"{dl_ctx.get('operating_ul_bandwidth_mhz', self.ul_bandwidth_mhz)}MHz"
        )
        print(
            "  UL ctx: "
            f"duplex={ul_ctx.get('duplex_mode', self.duplex_mode)}, "
            f"fr={ul_ctx.get('fr', 'FR1')}, "
            f"Rx/Tx={ul_ctx.get('rx', self.dl_layers)}/{ul_ctx.get('tx', self.ul_layers)}, "
            f"UEmaxBW_DL/UL={ul_ctx.get('ue_max_dl_bandwidth_mhz', '-')}/"
            f"{ul_ctx.get('ue_max_ul_bandwidth_mhz', '-')}MHz, "
            f"OpBW_DL/UL={ul_ctx.get('operating_dl_bandwidth_mhz', '-')}/"
            f"{ul_ctx.get('operating_ul_bandwidth_mhz', '-')}MHz"
        )
        print(
            "  UL Tx split: "
            f"base_tx={self.ue_power_tx}, "
            f"pusch_tx={self.ue_power_pusch_tx}, "
            f"pucch_tx={self.ue_power_pucch_tx}"
        )
        if self.ue_power_dl_inline_override or self.ue_power_ul_inline_override:
            print(
                "  UE power inline override: "
                f"DL={'ON' if self.ue_power_dl_inline_override else 'OFF'}, "
                f"UL={'ON' if self.ue_power_ul_inline_override else 'OFF'}"
            )
        print(f"Power debug text mode: {'ON' if self.debug_power else 'OFF'}")
        print(
            "Graphic debug: "
            f"BSR={'ON' if self.debug_graphic_show_bsr else 'OFF'}, "
            f"TBS={'ON' if self.debug_graphic_show_tbs else 'OFF'}, "
            f"ArrivalDetail={'ON' if self.debug_graphic_show_arrival_detail else 'OFF'}, "
            f"AxisMaxTBS={'ON' if self.debug_graphic_show_axis_max_tbs else 'OFF'}, "
            f"DRXTimers={'ON' if self.debug_graphic_show_drx_timers else 'OFF'}, "
            f"DCI-HARQ={'ON' if self.debug_graphic_show_dci_harq_id else 'OFF'}, "
            f"HARQTimerAllID={'ON' if self.debug_graphic_show_all_harq_timers else 'OFF'}"
        )
        print(
            "NACK prob DL/UL:",
            self.dl_nack_prob,
            self.ul_nack_prob,
        )
        print("Max TBS(bits) by slot type:")
        for st in ("D", "S", "U", "F"):
            dl_tbs = self._slot_tbs_bits(st, "DL")
            ul_tbs = self._slot_tbs_bits(st, "UL")
            print(
                f"  {st}: DL={dl_tbs}b (ov={self.overhead_ratio[st]['dl']:.2f}), "
                f"UL={ul_tbs}b (ov={self.overhead_ratio[st]['ul']:.2f})"
            )
        print("Traffic/Result(bits):")
        print(
            f"  DL tx={self.stats['dl_tx_bits']} acked={self.stats['dl_acked_bits']} "
            f"dropped={self.stats['dl_drop_bits']} queue_left={self.dl_queue_bits}"
        )
        print(
            f"  UL tx={self.stats['ul_tx_bits']} acked={self.stats['ul_acked_bits']} "
            f"dropped={self.stats['ul_drop_bits']} queue_left={self.ul_queue_bits}"
        )
        print(
            f"Control grants: DL={self.stats['dl_pdcch_count']}, UL={self.stats['ul_pdcch_count']}"
        )
        print(
            f"Retransmissions: DL={self.stats['dl_retx_count']}, UL={self.stats['ul_retx_count']}"
        )
        print(
            f"UE average power: {self.ue_avg_power:.3f} (active_energy={self.ue_active_energy:.3f}, "
            f"idle_energy={self.ue_idle_energy:.3f}, total_energy={self.ue_total_energy:.3f})"
        )

    @staticmethod
    def _percentile(sorted_values: List[float], p: float) -> float:
        if not sorted_values:
            return float("nan")
        if len(sorted_values) == 1:
            return float(sorted_values[0])
        idx = (p / 100.0) * (len(sorted_values) - 1)
        lo = int(math.floor(idx))
        hi = int(math.ceil(idx))
        if lo == hi:
            return float(sorted_values[lo])
        frac = idx - lo
        return sorted_values[lo] * (1.0 - frac) + sorted_values[hi] * frac

    def print_latency_percentiles(self) -> None:
        print("\n=== Burst Latency Percentiles ===")
        for direction, records in (("DL", self.latency_records_dl), ("UL", self.latency_records_ul)):
            values = sorted(r.latency_us for r in records)
            total_bursts = sum(1 for b in self.bursts.values() if b.direction == direction)
            if not values:
                print(f"{direction}: no completed bursts (completed=0/{total_bursts})")
                continue
            p50 = self._percentile(values, 50.0) / 1000.0
            p90 = self._percentile(values, 90.0) / 1000.0
            p99 = self._percentile(values, 99.0) / 1000.0
            min_ms = values[0] / 1000.0
            max_ms = values[-1] / 1000.0
            print(
                f"{direction}: completed={len(values)}/{total_bursts} "
                f"50%-tile={p50:.3f}ms 90%-tile={p90:.3f}ms 99%-tile={p99:.3f}ms "
                f"min={min_ms:.3f}ms max={max_ms:.3f}ms"
            )

    def get_power_breakdown(self) -> Dict[str, float]:
        slot_ms = self.slot_length_ms

        active_energy = {
            "PDCCH": 0.0,
            "PDSCH": 0.0,
            "PUCCH": 0.0,
            "PUSCH": 0.0,
            "PDCCH+PDSCH": 0.0,
        }
        sleep_energy = {
            "DEEP": 0.0,
            "LIGHT": 0.0,
            "MICRO": 0.0,
            "TRANSITION": 0.0,
            "MG": 0.0,
        }

        for log in self.logs:
            st = str(log.ue_active_state).upper()
            if st in active_energy and log.ue_active_power > 0.0:
                active_energy[st] += log.ue_active_power * slot_ms

            sst = str(log.ue_sleep_state).upper()
            if sst == "ACTIVE":
                continue
            if sst in sleep_energy:
                sleep_energy[sst] += log.ue_power * slot_ms
            elif sst.endswith("_SLEEP_TRANSITION") or sst.endswith("_TRANSITION"):
                sleep_energy["TRANSITION"] += log.ue_power * slot_ms

        out = dict(active_energy)
        out["SLEEP_DEEP"] = sleep_energy["DEEP"]
        out["SLEEP_LIGHT"] = sleep_energy["LIGHT"]
        out["SLEEP_MICRO"] = sleep_energy["MICRO"]
        out["SLEEP_TRANSITION"] = sleep_energy["TRANSITION"]
        out["MG"] = sleep_energy["MG"]
        out["SLEEP_TOTAL"] = (
            sleep_energy["DEEP"]
            + sleep_energy["LIGHT"]
            + sleep_energy["MICRO"]
            + sleep_energy["TRANSITION"]
            + sleep_energy["MG"]
        )
        out["DL_COMBINED"] = (
            active_energy["PDCCH"] + active_energy["PDSCH"] + active_energy["PDCCH+PDSCH"]
        )
        out["UL_COMBINED"] = active_energy["PUSCH"] + active_energy["PUCCH"]
        return out

    def print_ue_power_summary(self) -> None:
        sim_ms = self.simulation_time_ms if self.simulation_time_ms > 0.0 else 1.0
        pwr = self.get_power_breakdown()

        pdcch_e = pwr["PDCCH"]
        pdsch_e = pwr["PDSCH"]
        pucch_e = pwr["PUCCH"]
        pusch_e = pwr["PUSCH"]
        pdcch_pdsch_e = pwr["PDCCH+PDSCH"]
        dl_combo_e = pwr["DL_COMBINED"]
        ul_combo_e = pwr["UL_COMBINED"]
        sleep_deep_e = pwr["SLEEP_DEEP"]
        sleep_light_e = pwr["SLEEP_LIGHT"]
        sleep_micro_e = pwr["SLEEP_MICRO"]
        sleep_transition_e = pwr["SLEEP_TRANSITION"]
        mg_e = pwr["MG"]
        sleep_total_e = pwr["SLEEP_TOTAL"]

        def _avg_power(energy: float) -> float:
            return energy / sim_ms

        print("\n=== UE Power Summary ===")
        print(f"Sleep mode: {self.sleep_mode}")
        print(f"Average power: {self.ue_avg_power:.3f}")
        print(
            f"Energy(active/idle/total): "
            f"{self.ue_active_energy:.3f}/{self.ue_idle_energy:.3f}/{self.ue_total_energy:.3f}"
        )
        print("\nPower Breakdown (Energy / AvgPower):")
        print("  -----------------------------------------------")
        print("  State                Energy        AvgPower")
        print("  -----------------------------------------------")
        print(f"  PDCCH only       {pdcch_e:10.3f}    {_avg_power(pdcch_e):10.3f}")
        print(f"  PDSCH only       {pdsch_e:10.3f}    {_avg_power(pdsch_e):10.3f}")
        print(f"  PUCCH            {pucch_e:10.3f}    {_avg_power(pucch_e):10.3f}")
        print(f"  PUSCH            {pusch_e:10.3f}    {_avg_power(pusch_e):10.3f}")
        print(f"  PDCCH+PDSCH      {pdcch_pdsch_e:10.3f}    {_avg_power(pdcch_pdsch_e):10.3f}")
        print("  -----------------------------------------------")
        print(f"  Sleep-Deep       {sleep_deep_e:10.3f}    {_avg_power(sleep_deep_e):10.3f}")
        print(f"  Sleep-Light      {sleep_light_e:10.3f}    {_avg_power(sleep_light_e):10.3f}")
        print(f"  Sleep-Micro      {sleep_micro_e:10.3f}    {_avg_power(sleep_micro_e):10.3f}")
        print(
            f"  Sleep-Transition {sleep_transition_e:10.3f}    "
            f"{_avg_power(sleep_transition_e):10.3f}"
        )
        print(f"  MG               {mg_e:10.3f}    {_avg_power(mg_e):10.3f}")
        print("  -----------------------------------------------")
        print("  Group Totals         Energy        AvgPower")
        print("  -----------------------------------------------")
        print(f"  DL (PDCCH+PDSCH) {dl_combo_e:10.3f}    {_avg_power(dl_combo_e):10.3f}")
        print(f"  UL (PUSCH+PUCCH) {ul_combo_e:10.3f}    {_avg_power(ul_combo_e):10.3f}")
        print(f"  Sleep-Total      {sleep_total_e:10.3f}    {_avg_power(sleep_total_e):10.3f}")
        print("  -----------------------------------------------")
        total_e = dl_combo_e + ul_combo_e + sleep_total_e
        print(f"  Total            {total_e:10.3f}    {_avg_power(total_e):10.3f}")
        print("  -----------------------------------------------")

        counts: Dict[str, int] = {}
        for log in self.logs:
            st = str(log.ue_sleep_state).upper()
            counts[st] = counts.get(st, 0) + 1
        if counts:
            items = ", ".join(f"{k}:{v}" for k, v in sorted(counts.items()))
            print(f"Slot state counts: {items}")

    def print_timeline(self, max_slots: Optional[int] = None) -> None:
        print("\n=== Per-Slot Timeline ===")
        limit = self.num_slots if max_slots is None else min(max_slots, self.num_slots)
        for log in self.logs[:limit]:
            print(
                f"[slot {log.slot:04d}] t={log.time_ms:.3f}ms type={log.slot_type} "
                f"arrivals(DL/UL)={log.arrival_dl_bits}/{log.arrival_ul_bits}b"
            )
            if log.arrival_dl_flows:
                print(f"  ARR_DL : {', '.join(log.arrival_dl_flows)}")
            if log.arrival_ul_flows:
                print(f"  ARR_UL : {', '.join(log.arrival_ul_flows)}")
            if log.mg_active:
                mg_lbl = ",".join(log.mg_ids) if log.mg_ids else "-"
                print(f"  MG     : ACTIVE ({mg_lbl})")
            if log.pdcch_events:
                print(f"  PDCCH  : {'; '.join(log.pdcch_events)}")
            elif log.pdcch_monitor:
                print("  PDCCH  : monitor(no DCI)")
            if log.pdsch_event:
                print(f"  PDSCH  : {log.pdsch_event}")
            if log.pusch_event:
                print(f"  PUSCH  : {log.pusch_event}")
            if log.pucch_events:
                print(f"  PUCCH  : {'; '.join(log.pucch_events)}")
            if self.cdrx_cfg.mode == "CDRX":
                print(
                    f"  DRX    : active={log.drx_active} mode={log.drx_cycle_mode} "
                    f"ON={log.drx_on_remain} INACT={log.drx_inact_remain} "
                    f"RTT(DL/UL)={log.drx_rtt_dl_remain}/{log.drx_rtt_ul_remain} "
                    f"RETX(DL/UL)={log.drx_retx_dl_remain}/{log.drx_retx_ul_remain}"
                )
            if str(log.ue_sleep_state).upper() != "ACTIVE":
                print(f"  SLEEP  : {log.ue_sleep_state} ({log.ue_power:.3f})")
            if self.debug_power and log.ue_power_debug:
                print(f"  UE_PWR : {log.ue_power_debug}")
            if log.notes:
                print(f"  NOTE   : {'; '.join(log.notes)}")

    def export_csv(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "slot",
                    "time_ms",
                    "slot_type",
                    "arrival_dl_bits",
                    "arrival_ul_bits",
                    "arrival_dl_flows",
                    "arrival_ul_flows",
                    "mg_active",
                    "mg_ids",
                    "pdcch_monitor",
                    "pdcch_events",
                    "pdsch_event",
                    "pdsch_tbs_bits",
                    "pusch_event",
                    "pusch_tbs_bits",
                    "pusch_bsr_bits",
                    "pucch_events",
                    "ue_active_state",
                    "ue_active_power",
                    "ue_sleep_state",
                    "ue_power",
                    "ue_tx_power_dbm",
                    "ue_tx_rb",
                    "drx_active",
                    "drx_cycle_mode",
                    "drx_on_remain",
                    "drx_inact_remain",
                    "drx_rtt_dl_remain",
                    "drx_rtt_ul_remain",
                    "drx_retx_dl_remain",
                    "drx_retx_ul_remain",
                    "ue_power_debug",
                    "notes",
                ]
            )
            for log in self.logs:
                w.writerow(
                    [
                        log.slot,
                        f"{log.time_ms:.3f}",
                        log.slot_type,
                        log.arrival_dl_bits,
                        log.arrival_ul_bits,
                        "|".join(log.arrival_dl_flows),
                        "|".join(log.arrival_ul_flows),
                        str(bool(log.mg_active)),
                        "|".join(log.mg_ids),
                        str(bool(log.pdcch_monitor)),
                        "|".join(log.pdcch_events),
                        log.pdsch_event or "",
                        log.pdsch_tbs_bits,
                        log.pusch_event or "",
                        log.pusch_tbs_bits,
                        "" if log.pusch_bsr_bits is None else str(log.pusch_bsr_bits),
                        "|".join(log.pucch_events),
                        log.ue_active_state,
                        f"{log.ue_active_power:.6f}",
                        log.ue_sleep_state,
                        f"{log.ue_power:.6f}",
                        "" if log.ue_tx_power_dbm is None else f"{log.ue_tx_power_dbm:.6f}",
                        "" if log.ue_tx_rb is None else str(log.ue_tx_rb),
                        str(log.drx_active),
                        log.drx_cycle_mode,
                        log.drx_on_remain,
                        log.drx_inact_remain,
                        log.drx_rtt_dl_remain,
                        log.drx_rtt_ul_remain,
                        log.drx_retx_dl_remain,
                        log.drx_retx_ul_remain,
                        log.ue_power_debug,
                        "|".join(log.notes),
                    ]
                )

    def export_graphic(
        self,
        path: Path,
        max_slots: Optional[int] = None,
        slots_per_figure: Optional[int] = None,
        _window: Optional[Tuple[int, int, int, int]] = None,
    ) -> None:
        if plt is None or Rectangle is None or Line2D is None:
            print("\nGraphic skipped: matplotlib is not available in this environment.")
            return

        limit_total = self.num_slots if max_slots is None else min(max_slots, self.num_slots)
        if limit_total <= 0:
            return

        if _window is None:
            spf = slots_per_figure
            if spf is None:
                spf = int(self.cfg.get("plot_slots_per_figure", 80))
            if spf <= 0:
                spf = limit_total

            total_parts = int(math.ceil(limit_total / float(spf)))
            if total_parts > 1:
                out_suffix = path.suffix if path.suffix else ".png"
                base_path = path if path.suffix else path.with_suffix(".png")
                for idx in range(total_parts):
                    start_slot = idx * spf
                    end_slot = min(limit_total, start_slot + spf)
                    part_path = base_path.with_name(
                        f"{base_path.stem}_part{idx+1:03d}{out_suffix}"
                    )
                    self.export_graphic(
                        part_path,
                        max_slots=limit_total,
                        slots_per_figure=spf,
                        _window=(start_slot, end_slot, idx + 1, total_parts),
                    )
                return
            _window = (0, limit_total, 1, 1)

        start_slot, end_slot, part_idx, total_parts = _window
        limit = end_slot - start_slot
        if limit <= 0:
            return

        has_mg_visual = bool(self.measurement_gaps)
        row_y = {
            "DRX": -1.0,
            "PUCCH": 0.0,
            "PUSCH": 1.0,
            "PDSCH": 2.0,
            "PDCCH": 3.0,
            "ARR_UL": 5.92,
            "ARR_DL": 6.20,
        }
        if has_mg_visual:
            row_y["MG"] = -1.82
        row_color = {
            "PDCCH": "#f4a261",
            "PDSCH": "#2a9d8f",
            "PUSCH": "#457b9d",
            "PUCCH": "#e76f51",
        }
        pdcch_monitor_color = "#fde9d6"
        slot_type_color = {
            "D": "#fde2e4",
            "S": "#fff1e6",
            "U": "#e0fbfc",
            "F": "#e9ecef",
        }
        sleep_color = {
            "ACTIVE": "#ffffff",
            "MICRO": "#ffe8a1",
            "LIGHT": "#c3f0ca",
            "DEEP": "#95d5b2",
            "TRANSITION": "#c7c7c7",
        }
        mg_color = {
            "ACTIVE": "#d8efff",
            "INACTIVE": "#ffffff",
        }
        timer_rows: List[Dict[str, Any]] = [
            {"key": "T_ON", "label": "ON_DURATION", "source": "attr", "attr": "drx_on_remain"},
            {"key": "T_INACT", "label": "INACTIVITY", "source": "attr", "attr": "drx_inact_remain"},
        ]
        if self.debug_graphic_show_all_harq_timers:
            for hid in range(self.dl_harq_process_count):
                timer_rows.append(
                    {
                        "key": f"T_RTT_DL_H{hid}",
                        "label": f"HARQ-RTT-DL-H{hid}",
                        "source": "map",
                        "map_attr": "drx_rtt_dl_by_hid",
                        "hid": hid,
                    }
                )
                timer_rows.append(
                    {
                        "key": f"T_RETX_DL_H{hid}",
                        "label": f"RETX-DL-H{hid}",
                        "source": "map",
                        "map_attr": "drx_retx_dl_by_hid",
                        "hid": hid,
                    }
                )
            for hid in range(self.ul_harq_process_count):
                timer_rows.append(
                    {
                        "key": f"T_RTT_UL_H{hid}",
                        "label": f"HARQ-RTT-UL-H{hid}",
                        "source": "map",
                        "map_attr": "drx_rtt_ul_by_hid",
                        "hid": hid,
                    }
                )
                timer_rows.append(
                    {
                        "key": f"T_RETX_UL_H{hid}",
                        "label": f"RETX-UL-H{hid}",
                        "source": "map",
                        "map_attr": "drx_retx_ul_by_hid",
                        "hid": hid,
                    }
                )
        else:
            timer_rows.extend(
                [
                    {
                        "key": "T_RTT_DL",
                        "label": "HARQ-RTT-DL (max)",
                        "source": "attr",
                        "attr": "drx_rtt_dl_remain",
                    },
                    {
                        "key": "T_RETX_DL",
                        "label": "RETX-DL (max)",
                        "source": "attr",
                        "attr": "drx_retx_dl_remain",
                    },
                    {
                        "key": "T_RTT_UL",
                        "label": "HARQ-RTT-UL (max)",
                        "source": "attr",
                        "attr": "drx_rtt_ul_remain",
                    },
                    {
                        "key": "T_RETX_UL",
                        "label": "RETX-UL (max)",
                        "source": "attr",
                        "attr": "drx_retx_ul_remain",
                    },
                ]
            )
        timer_anchor_key = "MG" if has_mg_visual else "DRX"
        timer_top = row_y[timer_anchor_key] - 0.38
        timer_step = 0.22
        for i, tr in enumerate(timer_rows):
            row_y[str(tr["key"])] = timer_top - (i * timer_step)
        link_style = {
            "pdcch_pdsch": {"color": "#bc6c25", "rad": -0.10, "ls": "solid", "lw": 1.0},
            "pdcch_pusch": {"color": "#1d3557", "rad": 0.10, "ls": "solid", "lw": 1.0},
            "pdsch_to_pucch": {"color": "#d62828", "rad": -0.20, "ls": "solid", "lw": 1.0},
            "dl_nack_to_pdcch": {"color": "#9d0208", "rad": 0.24, "ls": "dashed", "lw": 1.2},
            "ul_nack_to_pdcch": {"color": "#023e8a", "rad": 0.24, "ls": "dashed", "lw": 1.2},
            "sr_to_pdcch": {"color": "#6a4c93", "rad": 0.18, "ls": "solid", "lw": 1.1},
            "bsr_to_pdcch": {"color": "#2a9d8f", "rad": 0.18, "ls": "solid", "lw": 1.1},
            "burst_latency_dl": {"color": "#c1121f", "rad": -0.12, "ls": "solid", "lw": 1.1},
            "burst_latency_ul": {"color": "#005f73", "rad": -0.05, "ls": "solid", "lw": 1.1},
        }

        slot_w = self.slot_length_ms
        x_max = limit * slot_w
        window_start_ms = start_slot * slot_w
        window_end_ms = end_slot * slot_w
        window_start_us = int(round(window_start_ms * 1000.0))
        window_end_us = int(round(window_end_ms * 1000.0))
        channel_box_h = 0.5
        channel_box_yoff = 0.25
        fig_w = max(14.0, min(42.0, 6.0 + 0.16 * limit))
        fig_h = 9.4
        fig, ax = plt.subplots(figsize=(fig_w, fig_h), constrained_layout=True)

        # Duplex slot-pattern strip and SR markers.
        pattern_y = 4.20
        pattern_h = 0.20
        for slot in range(start_slot, end_slot):
            local_slot = slot - start_slot
            x0 = local_slot * slot_w
            stype = self.slot_type(slot)
            ax.add_patch(
                Rectangle(
                    (x0, pattern_y),
                    slot_w,
                    pattern_h,
                    facecolor=slot_type_color.get(stype, "#ffffff"),
                    edgecolor="#b7b7b7",
                    linewidth=0.5,
                    zorder=1,
                )
            )
            # Keep slot-type letters visible inside the strip.
            fs = 6 if limit <= 200 else 5
            ax.text(
                x0 + (slot_w * 0.5),
                pattern_y + (pattern_h * 0.5),
                stype,
                fontsize=fs,
                color="#3a3a3a",
                ha="center",
                va="center",
                zorder=3,
            )
        if self.ul_scheduling_mode == "SR":
            sr_mark_y0 = pattern_y + pattern_h + 0.01
            sr_mark_y1 = pattern_y + pattern_h + 0.05
            sr_text_y = pattern_y + pattern_h + 0.075
            min_sr_label_gap = max(slot_w * 2.2, 0.65)
            last_sr_label_x = -1e9
            for slot in range(start_slot, end_slot):
                if slot not in self.sr_opportunity_slots:
                    continue
                local_slot = slot - start_slot
                x_mid = local_slot * slot_w + (slot_w * 0.5)
                ax.plot(
                    [x_mid, x_mid],
                    [sr_mark_y0, sr_mark_y1],
                    color="#6a4c93",
                    lw=1.0,
                    alpha=0.85,
                    zorder=4,
                )
                # Keep SR text visible, with spacing to reduce overlap.
                if (x_mid - last_sr_label_x) >= min_sr_label_gap:
                    ax.text(
                        x_mid,
                        sr_text_y,
                        "SR",
                        fontsize=6,
                        color="#6a4c93",
                        ha="center",
                        va="bottom",
                        zorder=5,
                        bbox={
                            "facecolor": "white",
                            "edgecolor": "none",
                            "alpha": 0.72,
                            "pad": 0.12,
                        },
                    )
                    last_sr_label_x = x_mid

        if self.measurement_gaps:
            # Draw one bidirectional-arrow marker per contiguous MG region on slot strip.
            mg_arrow_y = pattern_y + pattern_h + 0.108
            mg_label_y = mg_arrow_y + 0.020
            mg_col = "#0077b6"

            slot = start_slot
            while slot < end_slot:
                if not self._is_measurement_gap_slot(slot):
                    slot += 1
                    continue
                seg_start = slot
                while slot < end_slot and self._is_measurement_gap_slot(slot):
                    slot += 1
                seg_end = slot - 1

                x_start = (seg_start - start_slot) * slot_w
                x_end = ((seg_end - start_slot) + 1) * slot_w
                seg_w = max(slot_w, x_end - x_start)
                pad = min(max(slot_w * 0.08, 0.015), seg_w * 0.12)
                xa = x_start + pad
                xb = x_end - pad
                ax.annotate(
                    "",
                    xy=(xb, mg_arrow_y),
                    xytext=(xa, mg_arrow_y),
                    arrowprops={
                        "arrowstyle": "<->",
                        "color": mg_col,
                        "lw": 1.1,
                        "alpha": 0.92,
                    },
                    zorder=4,
                )
                ax.text(
                    (x_start + x_end) * 0.5,
                    mg_label_y,
                    "MG",
                    fontsize=6,
                    color=mg_col,
                    ha="center",
                    va="bottom",
                    zorder=5,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.72,
                        "pad": 0.12,
                    },
                )

        # DRX timer rows with per-slot values.
        if self.debug_graphic_show_drx_timers:
            timer_box_h = 0.18

            def _timer_value(src_log: SlotLog, row: Dict[str, Any]) -> int:
                if str(row.get("source", "attr")) == "attr":
                    attr = str(row.get("attr", ""))
                    return int(getattr(src_log, attr, 0))
                map_attr = str(row.get("map_attr", ""))
                hid = int(row.get("hid", -1))
                d = getattr(src_log, map_attr, {}) or {}
                return int(d.get(hid, 0))

            for slot in range(start_slot, end_slot):
                local_slot = slot - start_slot
                x0 = local_slot * slot_w
                log = self.logs[slot]
                for tr in timer_rows:
                    t_key = str(tr["key"])
                    y = row_y[t_key]
                    val = _timer_value(log, tr)
                    face = "#edf6ff" if val > 0 else "#f5f6f7"
                    txt_color = "#1d3557" if val > 0 else "#6c757d"
                    ax.add_patch(
                        Rectangle(
                            (x0, y - timer_box_h / 2.0),
                            slot_w,
                            timer_box_h,
                            facecolor=face,
                            edgecolor="#d0d7de",
                            linewidth=0.45,
                            zorder=1,
                        )
                    )
                    ax.text(
                        x0 + slot_w * 0.5,
                        y,
                        str(val),
                        fontsize=4.7,
                        color=txt_color,
                        ha="center",
                        va="center",
                        zorder=3,
                    )

        # 4-channel grid and colored occupancy.
        for slot in range(start_slot, end_slot):
            local_slot = slot - start_slot
            x0 = local_slot * slot_w
            log = self.logs[slot]
            stype = self.slot_type(slot)
            pdcch_monitoring = bool(log.pdcch_monitor)
            used = {
                "PDCCH": bool(log.pdcch_events),
                "PDSCH": bool(log.pdsch_event),
                "PUSCH": bool(log.pusch_event),
                "PUCCH": bool(log.pucch_events),
            }

            for track in ("PUCCH", "PUSCH", "PDSCH", "PDCCH"):
                y0 = row_y[track]
                ax.add_patch(
                    Rectangle(
                        (x0, y0 + channel_box_yoff),
                        slot_w,
                        channel_box_h,
                        facecolor="#f8f9fa",
                        edgecolor="#cfd4da",
                        linewidth=0.5,
                        zorder=1,
                    )
                )
                if track == "PDCCH" and (not used[track]) and pdcch_monitoring:
                    ax.add_patch(
                        Rectangle(
                            (x0, y0 + channel_box_yoff),
                            slot_w,
                            channel_box_h,
                            facecolor=pdcch_monitor_color,
                            edgecolor="#d6b99b",
                            linewidth=0.6,
                            alpha=0.65,
                            zorder=2,
                        )
                    )
                if used[track]:
                    ax.add_patch(
                        Rectangle(
                            (x0, y0 + channel_box_yoff),
                            slot_w,
                            channel_box_h,
                            facecolor=row_color[track],
                            edgecolor="#4a4a4a",
                            linewidth=0.7,
                            alpha=0.82,
                            zorder=2,
                        )
                    )

            if any("RETX" in e for e in log.pdcch_events):
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PDCCH"] + channel_box_yoff + 0.10,
                    "RETX",
                    ha="center",
                    va="center",
                    fontsize=6,
                    color="#7f0000",
                    zorder=5,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.55,
                        "pad": 0.2,
                    },
                )
            has_ndi_dl = any(
                ("DL-NDI" in e) or ("NDI-DL" in e) or ("DL NEW grant" in e)
                for e in log.pdcch_events
            )
            has_ndi_ul = any(
                ("UL-NDI" in e)
                or ("NDI-UL" in e)
                or ("UL NEW grant" in e)
                or ("UL BSR grant" in e)
                or ("UL DATA grant" in e)
                for e in log.pdcch_events
            )
            ndi_labels: List[str] = []
            if has_ndi_dl:
                ndi_labels.append("DL-NDI")
            if has_ndi_ul:
                ndi_labels.append("UL-NDI")
            if ndi_labels:
                if len(ndi_labels) == 1:
                    ndi_pos = [0.34]
                else:
                    ndi_pos = [0.38, 0.30]
                for lb, yoff in zip(ndi_labels, ndi_pos):
                    ax.text(
                        x0 + (slot_w * 0.5),
                        row_y["PDCCH"] + channel_box_yoff + yoff,
                        lb,
                        ha="center",
                        va="center",
                        fontsize=5.8,
                        color="#0b3d2e",
                        zorder=5,
                        bbox={
                            "facecolor": "white",
                            "edgecolor": "none",
                            "alpha": 0.55,
                            "pad": 0.2,
                        },
                    )
            if self.debug_graphic_show_dci_harq_id and log.pdcch_events:
                hid_labels: List[str] = []
                for ev in log.pdcch_events:
                    m = re.search(r"\[(DL|UL)-HID=([0-9?]+)\]", ev)
                    if not m:
                        continue
                    d = str(m.group(1))
                    hid = str(m.group(2))
                    short = f"{d}-H{hid}"
                    if short not in hid_labels:
                        hid_labels.append(short)
                if hid_labels:
                    ax.text(
                        x0 + (slot_w * 0.5),
                        row_y["PDCCH"] + channel_box_yoff + 0.22,
                        " / ".join(hid_labels),
                        ha="center",
                        va="center",
                        fontsize=5.4,
                        color="#3b3b3b",
                        zorder=5,
                        bbox={
                            "facecolor": "white",
                            "edgecolor": "none",
                            "alpha": 0.58,
                            "pad": 0.2,
                        },
                    )
            if log.pdsch_event and "RETX" in log.pdsch_event:
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PDSCH"] + channel_box_yoff + 0.10,
                    "RETX",
                    ha="center",
                    va="center",
                    fontsize=6,
                    color="#7f0000",
                    zorder=5,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.55,
                        "pad": 0.2,
                    },
                )
            if log.pusch_event and "RETX" in log.pusch_event:
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PUSCH"] + channel_box_yoff + 0.18,
                    "RETX",
                    ha="center",
                    va="center",
                    fontsize=6,
                    color="#7f0000",
                    zorder=5,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.55,
                        "pad": 0.2,
                    },
                )
            if self.debug_graphic_show_bsr and (log.pusch_bsr_bits is not None):
                if log.pusch_is_bsr_only:
                    bsr_y = row_y["PUSCH"] + channel_box_yoff + 0.08
                    bsr_font = 5
                    bsr_alpha = 0.70
                else:
                    bsr_y = row_y["PUSCH"] + channel_box_yoff + (
                        0.14 if self.debug_graphic_show_tbs else 0.06
                    )
                    bsr_font = 5
                    bsr_alpha = 0.62
                ax.text(
                    x0 + (slot_w * 0.5),
                    bsr_y,
                    f"BSR = {log.pusch_bsr_bits}b",
                    ha="center",
                    va="center",
                    fontsize=bsr_font,
                    color="#003049",
                    zorder=7,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": bsr_alpha,
                        "pad": 0.2,
                    },
                )
            harq_events = [str(e) for e in log.pucch_events if "HARQ" in str(e).upper()]
            has_harq = len(harq_events) > 0
            has_sr = any(("SR" in str(e).upper()) and ("HARQ" not in str(e).upper()) for e in log.pucch_events)
            if has_harq or has_sr:
                has_ack = any("ACK" in e.upper() and "NACK" not in e.upper() for e in harq_events)
                has_nack = any("NACK" in e.upper() for e in harq_events)
                if has_harq:
                    if has_ack and has_nack:
                        harq_label = "HARQ-MIX"
                    elif has_nack:
                        harq_label = "HARQ-NACK"
                    elif has_ack:
                        harq_label = "HARQ-ACK"
                    else:
                        harq_label = "HARQ"
                else:
                    harq_label = ""

                if has_harq and has_sr:
                    label = f"{harq_label}+SR"
                elif has_harq:
                    label = harq_label
                else:
                    label = "SR"
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PUCCH"] + channel_box_yoff + 0.10,
                    label,
                    ha="center",
                    va="center",
                    fontsize=6,
                    color="#5a1a01",
                    zorder=5,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.55,
                        "pad": 0.2,
                    },
                )
            if log.pdsch_tb_index is not None:
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PDSCH"] + channel_box_yoff + (channel_box_h * 0.55),
                    str(log.pdsch_tb_index),
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="black",
                    zorder=6,
                )
            if log.pusch_tb_index is not None:
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PUSCH"] + channel_box_yoff + (channel_box_h * 0.55),
                    str(log.pusch_tb_index),
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="black",
                    zorder=6,
                )
            elif log.pusch_is_bsr_only:
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PUSCH"] + channel_box_yoff + (channel_box_h * 0.55),
                    "BSR",
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="black",
                    zorder=6,
                )
            if log.pdsch_mac_ce:
                ce_raw = str(log.pdsch_mac_ce).upper()
                ce_label = "DRX CMD" if ce_raw == "DRX_COMMAND" else "LONG DRX CMD"
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PDSCH"] + channel_box_yoff - 0.06,
                    ce_label,
                    ha="center",
                    va="center",
                    fontsize=5.2,
                    color="#2f4858",
                    zorder=7,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.62,
                        "pad": 0.18,
                    },
                )
            if self.debug_graphic_show_tbs and log.pdsch_event and log.pdsch_tbs_bits > 0:
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PDSCH"] + channel_box_yoff + 0.06,
                    f"TBS={log.pdsch_tbs_bits}b",
                    ha="center",
                    va="center",
                    fontsize=5,
                    color="#1f2d3d",
                    zorder=6,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.60,
                        "pad": 0.2,
                    },
                )
            if self.debug_graphic_show_tbs and log.pusch_event and log.pusch_tbs_bits > 0:
                ax.text(
                    x0 + (slot_w * 0.5),
                    row_y["PUSCH"] + channel_box_yoff + 0.06,
                    f"TBS={log.pusch_tbs_bits}b",
                    ha="center",
                    va="center",
                    fontsize=5,
                    color="#1f2d3d",
                    zorder=6,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.60,
                        "pad": 0.2,
                    },
                )

        # Combined DRX row (sleep color/label uses per-slot logs as source of truth).
        sleep_box_h = 0.58
        sleep_box_yoff = 0.21

        def _sleep_state_raw(slot_idx: int) -> str:
            if slot_idx < 0 or slot_idx >= len(self.logs):
                return "ACTIVE"
            s = str(self.logs[slot_idx].ue_sleep_state).upper().strip()
            return s if s else "ACTIVE"

        def _sleep_state_color_key(raw: str) -> str:
            s = str(raw).upper()
            if s in {"ACTIVE", "MICRO", "LIGHT", "DEEP"}:
                return s
            if s == "MG":
                # MG visualization is handled on dedicated MG row.
                return "ACTIVE"
            if s == "TRANSITION" or s.endswith("_SLEEP_TRANSITION") or s.endswith("_TRANSITION"):
                return "TRANSITION"
            return "ACTIVE"

        def _sleep_state_label(raw: str) -> str:
            s = str(raw).upper()
            if s in {"MICRO", "LIGHT", "DEEP"}:
                return s.title()
            if s == "MG":
                return "MG"
            if s == "TRANSITION":
                return "Transition"
            if s.endswith("_SLEEP_TRANSITION"):
                base = s[: -len("_SLEEP_TRANSITION")]
                return f"{base.title()} Tr"
            if s.endswith("_TRANSITION"):
                base = s[: -len("_TRANSITION")]
                return f"{base.title()} Tr"
            return s.title()

        for slot in range(start_slot, end_slot):
            local_slot = slot - start_slot
            x0 = local_slot * slot_w
            raw_state = _sleep_state_raw(slot)
            color_key = _sleep_state_color_key(raw_state)
            face = sleep_color.get(color_key, "#ffffff")
            ax.add_patch(
                Rectangle(
                    (x0, row_y["DRX"] + sleep_box_yoff),
                    slot_w,
                    sleep_box_h,
                    facecolor=face,
                    edgecolor="#cfd4da",
                    linewidth=0.5,
                    zorder=1,
                )
            )

        # Draw DRX state line continuously across slots.
        drx_y_top = row_y["DRX"] + sleep_box_yoff + (sleep_box_h * 0.83)
        drx_y_bottom = row_y["DRX"] + sleep_box_yoff + (sleep_box_h * 0.17)
        drx_line_color = "#2f3e46"

        def _drx_line_y(slot_idx: int) -> float:
            return drx_y_top if bool(self.logs[slot_idx].drx_active) else drx_y_bottom

        for slot in range(start_slot, end_slot):
            local_slot = slot - start_slot
            x0 = local_slot * slot_w
            x1 = x0 + slot_w
            y_cur = _drx_line_y(slot)
            ax.plot(
                [x0, x1],
                [y_cur, y_cur],
                color=drx_line_color,
                lw=1.15,
                alpha=0.92,
                zorder=4,
            )
            if slot + 1 < end_slot:
                y_next = _drx_line_y(slot + 1)
                if abs(y_next - y_cur) > 1e-12:
                    ax.plot(
                        [x1, x1],
                        [min(y_cur, y_next), max(y_cur, y_next)],
                        color=drx_line_color,
                        lw=1.15,
                        alpha=0.92,
                        zorder=4,
                    )

        # Sleep labels by contiguous segment for readability.
        cur = start_slot
        while cur < end_slot:
            drx_active_cur = bool(self.logs[cur].drx_active)
            state_raw = _sleep_state_raw(cur)
            state_key = _sleep_state_color_key(state_raw)
            nxt = cur + 1
            while nxt < end_slot:
                drx_active_next = bool(self.logs[nxt].drx_active)
                st2_raw = _sleep_state_raw(nxt)
                if (st2_raw != state_raw) or (drx_active_next != drx_active_cur):
                    break
                nxt += 1

            if state_key in {"MICRO", "LIGHT", "DEEP", "TRANSITION"}:
                label = _sleep_state_label(state_raw)
                x_mid = ((cur - start_slot) + (nxt - start_slot)) * 0.5 * slot_w
                ax.text(
                    x_mid,
                    row_y["DRX"] + sleep_box_yoff + (sleep_box_h * 0.5),
                    label,
                    fontsize=6.4,
                    color="#2d2d2d",
                    ha="center",
                    va="center",
                    zorder=3,
                )
            cur = nxt

        # Measurement-gap row (top line=MG active, bottom line=MG inactive).
        if has_mg_visual:
            mg_box_h = sleep_box_h
            mg_box_yoff = sleep_box_yoff
            for slot in range(start_slot, end_slot):
                local_slot = slot - start_slot
                x0 = local_slot * slot_w
                mg_on = self._is_measurement_gap_slot(slot)
                face = mg_color["ACTIVE"] if mg_on else mg_color["INACTIVE"]
                ax.add_patch(
                    Rectangle(
                        (x0, row_y["MG"] + mg_box_yoff),
                        slot_w,
                        mg_box_h,
                        facecolor=face,
                        edgecolor="#cfd4da",
                        linewidth=0.5,
                        zorder=1,
                    )
                )

            mg_y_top = row_y["MG"] + mg_box_yoff + (mg_box_h * 0.83)
            mg_y_bottom = row_y["MG"] + mg_box_yoff + (mg_box_h * 0.17)
            mg_line_color = "#0b7285"

            def _mg_line_y(slot_idx: int) -> float:
                return mg_y_top if self._is_measurement_gap_slot(slot_idx) else mg_y_bottom

            for slot in range(start_slot, end_slot):
                local_slot = slot - start_slot
                x0 = local_slot * slot_w
                x1 = x0 + slot_w
                y_cur = _mg_line_y(slot)
                ax.plot(
                    [x0, x1],
                    [y_cur, y_cur],
                    color=mg_line_color,
                    lw=1.05,
                    alpha=0.95,
                    zorder=4,
                )
                if slot + 1 < end_slot:
                    y_next = _mg_line_y(slot + 1)
                    if abs(y_next - y_cur) > 1e-12:
                        ax.plot(
                            [x1, x1],
                            [min(y_cur, y_next), max(y_cur, y_next)],
                            color=mg_line_color,
                            lw=1.05,
                            alpha=0.95,
                            zorder=4,
                        )

            # MG labels by contiguous segment.
            cur_mg = start_slot
            while cur_mg < end_slot:
                if not self._is_measurement_gap_slot(cur_mg):
                    cur_mg += 1
                    continue
                nxt_mg = cur_mg + 1
                while nxt_mg < end_slot and self._is_measurement_gap_slot(nxt_mg):
                    nxt_mg += 1
                x_mid = ((cur_mg - start_slot) + (nxt_mg - start_slot)) * 0.5 * slot_w
                ax.text(
                    x_mid,
                    row_y["MG"] + mg_box_yoff + (mg_box_h * 0.5),
                    "MG",
                    fontsize=6.4,
                    color="#2d2d2d",
                    ha="center",
                    va="center",
                    zorder=3,
                )
                cur_mg = nxt_mg

        # Top arrival arrows for DL/UL input traffic at exact arrival time (us-level on axis).
        dl_in_count = 0
        ul_in_count = 0
        for b in sorted(self.bursts.values(), key=lambda x: x.arrival_time_us):
            if b.arrival_time_us < window_start_us or b.arrival_time_us >= window_end_us:
                continue
            x_arr = (b.arrival_time_us / 1000.0) - window_start_ms
            if b.direction == "DL":
                dl_in_count += 1
                x_mark = x_arr - (slot_w * 0.10)
                color = "#c1121f"
                y_top = row_y["ARR_DL"] + 0.02
                label = f"DL in {b.flow_id} B{b.flow_burst_no}:{b.bits_total}b"
                label_y = y_top + 0.02 + (0.06 * (dl_in_count % 3))
            else:
                ul_in_count += 1
                x_mark = x_arr + (slot_w * 0.10)
                color = "#005f73"
                y_top = row_y["ARR_UL"] + 0.02
                label = f"UL in {b.flow_id} B{b.flow_burst_no}:{b.bits_total}b"
                label_y = y_top + 0.02 + (0.06 * (ul_in_count % 3))

            ax.annotate(
                "",
                xy=(x_mark, pattern_y + pattern_h + 0.06),
                xytext=(x_mark, y_top),
                arrowprops={
                    "arrowstyle": "-|>",
                    "color": color,
                    "lw": 1.1,
                    "alpha": 0.9,
                },
                zorder=5,
            )
            # Show input flow and burst size (with soft cap for readability).
            if self.debug_graphic_show_arrival_detail and (
                (b.direction == "DL" and dl_in_count <= 80)
                or (b.direction == "UL" and ul_in_count <= 80)
            ):
                ax.text(
                    x_mark,
                    label_y,
                    label,
                    color=color,
                    fontsize=5.8,
                    ha="center",
                    va="bottom",
                    zorder=6,
                    bbox={
                        "facecolor": "white",
                        "edgecolor": "none",
                        "alpha": 0.62,
                        "pad": 0.15,
                    },
                )

        # Event relationship arrows.
        for link in self.visual_links:
            if link.src_slot < start_slot or link.src_slot >= end_slot:
                continue
            if link.dst_slot < start_slot or link.dst_slot >= end_slot:
                continue
            if link.src_track not in row_y or link.dst_track not in row_y:
                continue
            st = link_style.get(link.kind)
            if st is None:
                continue

            if link.src_time_us is not None:
                x1 = (link.src_time_us / 1000.0) - window_start_ms
            else:
                x1 = (link.src_slot - start_slot) * slot_w + (slot_w * 0.5)
            if link.src_track == "ARR_DL":
                x1 -= slot_w * 0.10
            elif link.src_track == "ARR_UL":
                x1 += slot_w * 0.10
            if link.src_track in {"ARR_DL", "ARR_UL"}:
                y1 = row_y[link.src_track] + 0.02
            else:
                y1 = row_y[link.src_track] + channel_box_yoff + (channel_box_h * 0.5)
            if link.dst_time_us is not None:
                x2 = (link.dst_time_us / 1000.0) - window_start_ms
            else:
                x2 = (link.dst_slot - start_slot) * slot_w + (slot_w * 0.5)
            if link.dst_track == "ARR_DL":
                x2 -= slot_w * 0.10
            elif link.dst_track == "ARR_UL":
                x2 += slot_w * 0.10
            if link.dst_track in {"ARR_DL", "ARR_UL"}:
                y2 = row_y[link.dst_track] + 0.02
            else:
                y2 = row_y[link.dst_track] + channel_box_yoff + (channel_box_h * 0.5)

            if link.kind in {"burst_latency_dl", "burst_latency_ul"}:
                lane_y = 5.58 if link.kind == "burst_latency_dl" else 5.42
                # L-shaped latency arrow:
                # 1) vertical leg from DL/UL arrival start, 2) horizontal arrow along time axis.
                ax.plot(
                    [x1, x1],
                    [y1, lane_y],
                    color=st["color"],
                    lw=st["lw"],
                    linestyle=st["ls"],
                    alpha=0.88,
                    zorder=7,
                )
                ax.annotate(
                    "",
                    xy=(x2, lane_y),
                    xytext=(x1, lane_y),
                    arrowprops={
                        "arrowstyle": "->",
                        "color": st["color"],
                        "lw": st["lw"],
                        "linestyle": st["ls"],
                        "alpha": 0.88,
                    },
                    zorder=7,
                )
                # Numeric latency label over the horizontal delay arrow.
                b = self.bursts.get(link.packet_id)
                if b is not None and b.completion_slot is not None:
                    if b.completion_time_us is not None:
                        latency_us = max(0, b.completion_time_us - b.arrival_time_us)
                    else:
                        latency_us = max(
                            0,
                            ((b.completion_slot + 1) * self.slot_length_us) - b.arrival_time_us,
                        )
                    latency_ms = latency_us / 1000.0
                    xm = (x1 + x2) * 0.5
                    ym = lane_y + 0.05
                    ax.text(
                        xm,
                        ym,
                        f"{latency_ms:.3f}ms",
                        fontsize=6,
                        color=st["color"],
                        ha="center",
                        va="bottom",
                        zorder=8,
                        bbox={
                            "facecolor": "white",
                            "edgecolor": "none",
                            "alpha": 0.55,
                            "pad": 0.4,
                        },
                    )
                # End marker down to actual completion event row.
                ax.plot(
                    [x2, x2],
                    [lane_y, y2],
                    color=st["color"],
                    lw=0.8,
                    linestyle=":",
                    alpha=0.55,
                    zorder=6,
                )
            else:
                ax.annotate(
                    "",
                    xy=(x2, y2),
                    xytext=(x1, y1),
                    arrowprops={
                        "arrowstyle": "->",
                        "color": st["color"],
                        "lw": st["lw"],
                        "linestyle": st["ls"],
                        "alpha": 0.88,
                        "connectionstyle": f"arc3,rad={st['rad']}",
                    },
                    zorder=7,
                )
        # Axis / legend formatting.
        if self.duplex_mode == "TDD":
            base_title = (
                "5G Slot Timeline Graphic "
                f"(TDD:{self.tdd_pattern}, SCS={self.scs_khz}kHz, "
                f"BW DL/UL={self.dl_bandwidth_mhz}/{self.ul_bandwidth_mhz}MHz)"
            )
        else:
            base_title = (
                "5G Slot Timeline Graphic "
                f"(FDD, SCS={self.scs_khz}kHz, "
                f"BW DL/UL={self.dl_bandwidth_mhz}/{self.ul_bandwidth_mhz}MHz)"
            )
        w_start_ms = start_slot * slot_w
        w_end_ms = end_slot * slot_w
        title = (
            f"{base_title}  window slot[{start_slot}:{end_slot-1}] "
            f"time[{w_start_ms:.1f},{w_end_ms:.1f})ms"
        )
        if total_parts > 1:
            title += f"  part {part_idx}/{total_parts}"
        ax.set_title(title, fontsize=12, pad=14)
        ax.set_xlabel("Time (ms)")
        ax.set_ylabel("")
        ax.set_xlim(0.0, x_max)
        timer_y_values = [row_y[str(tr["key"])] for tr in timer_rows]
        y_min = (min(timer_y_values) - 0.30) if timer_y_values else -2.75
        ax.set_ylim(y_min, 6.55)
        dl_max_slot_tbs = max(
            self._slot_tbs_bits(st, "DL") for st in ("D", "S", "F", "U")
        )
        ul_max_slot_tbs = max(
            self._slot_tbs_bits(st, "UL") for st in ("D", "S", "F", "U")
        )
        tick_pairs: List[Tuple[float, str]] = []
        for tr in timer_rows:
            tick_pairs.append((row_y[str(tr["key"])], str(tr["label"])))
        if has_mg_visual:
            tick_pairs.append((row_y["MG"] + 0.25, "MG"))
        tick_pairs.extend(
            [
                (-0.5, "DRX"),
                (0.5, "PUCCH"),
                (1.5, "PUSCH"),
                (2.5, "PDSCH"),
                (3.5, "PDCCH"),
            ]
        )
        tick_pairs.sort(key=lambda x: x[0])
        ax.set_yticks([p[0] for p in tick_pairs])
        ax.set_yticklabels([p[1] for p in tick_pairs])
        if self.debug_graphic_show_axis_max_tbs:
            # Place max-TBS text directly under PUSCH/PDSCH labels with a small point offset.
            ax.annotate(
                f"Max TBS = {ul_max_slot_tbs:,}b",
                xy=(0.0, 1.5),
                xycoords=("axes fraction", "data"),
                xytext=(-10, -8),
                textcoords="offset points",
                ha="right",
                va="top",
                fontsize=6,
                color="#444444",
                annotation_clip=False,
            )
            ax.annotate(
                f"Max TBS = {dl_max_slot_tbs:,}b",
                xy=(0.0, 2.5),
                xycoords=("axes fraction", "data"),
                xytext=(-10, -8),
                textcoords="offset points",
                ha="right",
                va="top",
                fontsize=6,
                color="#444444",
                annotation_clip=False,
            )
        ax.grid(axis="x", linestyle=":", linewidth=0.6, alpha=0.35)

        if limit <= 60:
            step_slots = max(1, limit // 12)
        elif limit <= 240:
            step_slots = max(5, limit // 12)
        else:
            step_slots = max(10, limit // 12)
        tick_slots = list(range(0, limit + 1, step_slots))
        if not tick_slots or tick_slots[-1] != limit:
            tick_slots.append(limit)
        ax.set_xticks([s * slot_w for s in tick_slots])
        ax.set_xticklabels(
            [f"{(start_slot + s) * slot_w:.1f}" for s in tick_slots],
            rotation=0,
        )

        legend_handles = [
            Rectangle((0, 0), 1, 1, facecolor=row_color["PDCCH"], edgecolor="#4a4a4a"),
            Rectangle((0, 0), 1, 1, facecolor=pdcch_monitor_color, edgecolor="#d6b99b"),
            Rectangle((0, 0), 1, 1, facecolor=row_color["PDSCH"], edgecolor="#4a4a4a"),
            Rectangle((0, 0), 1, 1, facecolor=row_color["PUSCH"], edgecolor="#4a4a4a"),
            Rectangle((0, 0), 1, 1, facecolor=row_color["PUCCH"], edgecolor="#4a4a4a"),
            Line2D([0], [0], color="#2f3e46", lw=1.2),
            Line2D([0], [0], color="#2f3e46", lw=1.2),
        ]
        legend_labels = [
            "PDCCH used",
            "PDCCH monitor (no DCI)",
            "PDSCH used",
            "PUSCH used",
            "PUCCH used",
            "DRX Active (top line)",
            "DRX Inactive (bottom line)",
        ]
        if has_mg_visual:
            legend_handles.extend(
                [
                    Line2D([0], [0], color="#0b7285", lw=1.2),
                    Line2D([0], [0], color="#0b7285", lw=1.2),
                ]
            )
            legend_labels.extend(
                [
                    "MG Active (top line)",
                    "MG Inactive (bottom line)",
                ]
            )
        legend_handles.extend(
            [
                Rectangle((0, 0), 1, 1, facecolor=sleep_color["MICRO"], edgecolor="#4a4a4a"),
                Rectangle((0, 0), 1, 1, facecolor=sleep_color["LIGHT"], edgecolor="#4a4a4a"),
                Rectangle((0, 0), 1, 1, facecolor=sleep_color["DEEP"], edgecolor="#4a4a4a"),
                Rectangle((0, 0), 1, 1, facecolor=sleep_color["TRANSITION"], edgecolor="#4a4a4a"),
            ]
        )
        legend_labels.extend(
            [
                "Sleep MICRO",
                "Sleep LIGHT",
                "Sleep DEEP",
                "Sleep Transition",
            ]
        )
        if has_mg_visual:
            legend_handles.append(
                Rectangle((0, 0), 1, 1, facecolor=mg_color["ACTIVE"], edgecolor="#4a4a4a")
            )
            legend_labels.append("MG Slot")
        legend_handles.extend(
            [
                Line2D([0], [0], color="#bc6c25", lw=1.2, label="PDCCH->PDSCH"),
                Line2D([0], [0], color="#1d3557", lw=1.2, label="PDCCH->PUSCH"),
                Line2D([0], [0], color="#d62828", lw=1.2, label="PDSCH->PUCCH"),
                Line2D([0], [0], color="#9d0208", lw=1.2, linestyle="dashed", label="DL NACK->PDCCH"),
                Line2D([0], [0], color="#023e8a", lw=1.2, linestyle="dashed", label="UL NACK->PDCCH"),
                Line2D([0], [0], color="#6a4c93", lw=1.2, label="SR->UL PDCCH"),
                Line2D([0], [0], color="#2a9d8f", lw=1.2, label="BSR->UL PDCCH"),
                Line2D([0], [0], color="#c1121f", lw=1.2, label="ARR_DL->done"),
                Line2D([0], [0], color="#005f73", lw=1.2, label="ARR_UL->done"),
            ]
        )
        legend_labels.extend(
            [
                "PDCCH->PDSCH",
                "PDCCH->PUSCH",
                "PDSCH->PUCCH(HARQ)",
                "PUCCH NACK->PDCCH(RETX)",
                "PUSCH NACK->PDCCH(RETX)",
                "SR->UL PDCCH",
                "BSR->UL PDCCH",
                "Burst latency DL",
                "Burst latency UL",
            ]
        )
        ax.legend(
            legend_handles,
            legend_labels,
            loc="upper center",
            bbox_to_anchor=(0.5, -0.10),
            ncol=6,
            fontsize=8,
            frameon=False,
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=300)
        plt.close(fig)
        print(f"\nGraphic exported: {path}")


def _randomize_offsets_for_case(case_cfg: Dict, rng: random.Random, offset_alignment: str) -> None:
    def _flow_period_us_frac(item: Dict[str, Any]) -> Fraction:
        if "periodicity_fps" in item:
            fps_raw = item.get("periodicity_fps")
            if isinstance(fps_raw, (int, float)):
                fps = Fraction(str(fps_raw))
            else:
                fps = NR5GSlotSimulator._to_fraction(fps_raw, "periodicity_fps")
            if fps <= 0:
                return Fraction(1, 1)
            return Fraction(1_000_000, 1) / fps
        raw = item.get("periodicity_us", 1)
        return NR5GSlotSimulator._to_fraction(raw, "periodicity_us")

    def _flow_period_us_int(item: Dict[str, Any]) -> int:
        frac = _flow_period_us_frac(item)
        if frac <= 0:
            return 1
        return max(1, int(math.floor(float(frac))))

    dl_cfg = case_cfg.get("dl_flows", [])
    ul_cfg = case_cfg.get("ul_flows", [])
    all_cfg = dl_cfg + ul_cfg
    if not all_cfg:
        return

    mode = str(offset_alignment).strip().lower()
    if mode not in {"aligned", "unaligned"}:
        mode = "unaligned"

    if mode == "aligned":
        periods = []
        for f in all_cfg:
            p = _flow_period_us_int(f)
            if p > 0:
                periods.append(p)
        if not periods:
            return
        align_base = min(periods)
        common_offset = int(rng.randrange(align_base))
        for f in all_cfg:
            p = _flow_period_us_int(f)
            f["offset_us"] = int(common_offset % p)
        return

    for f in all_cfg:
        p = _flow_period_us_int(f)
        f["offset_us"] = int(rng.randrange(p))


def _sanitize_run_name_token(raw: str) -> str:
    token = re.sub(r"[^A-Za-z0-9._-]+", "_", str(raw).strip())
    token = token.strip("._-")
    return token or "run"


def _make_timestamped_run_dir(base_dir: Path, config_name: Optional[str] = None) -> Path:
    base_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    suffix = _sanitize_run_name_token(config_name) if config_name else ""
    base_name = f"{ts}_{suffix}" if suffix else ts
    idx = 0
    while True:
        run_dir = base_dir / base_name if idx == 0 else base_dir / f"{base_name}_{idx:02d}"
        try:
            run_dir.mkdir(parents=True, exist_ok=False)
            return run_dir
        except FileExistsError:
            idx += 1


def _write_json(path: Path, obj: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, ensure_ascii=False)


def _write_text_lines(path: Path, lines: List[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def _calc_latency_stats_ms(values_us: List[float]) -> Optional[Dict[str, float]]:
    if not values_us:
        return None
    vals = sorted(values_us)
    return {
        "mean_ms": (sum(vals) / len(vals)) / 1000.0,
        "p50_ms": NR5GSlotSimulator._percentile(vals, 50.0) / 1000.0,
        "p90_ms": NR5GSlotSimulator._percentile(vals, 90.0) / 1000.0,
        "p99_ms": NR5GSlotSimulator._percentile(vals, 99.0) / 1000.0,
        "min_ms": vals[0] / 1000.0,
        "max_ms": vals[-1] / 1000.0,
    }


def _single_case_summary_lines(sim: NR5GSlotSimulator) -> List[str]:
    lines = []
    lines.append("=== Single Case Summary ===")
    lines.append(
        f"Duplex={sim.duplex_mode} "
        + (f"Pattern={sim.tdd_pattern} " if sim.duplex_mode == "TDD" else "")
        + (
            f"SCS={sim.scs_khz}kHz "
            f"BW_DL/UL={sim.dl_bandwidth_mhz}/{sim.ul_bandwidth_mhz}MHz "
            f"{sim._rb_summary_text().replace('RB DL/UL=', 'RB_DL/UL=')}"
        )
    )
    lines.append(
        f"Simulation time={sim.simulation_time_ms:.3f}ms, slots={sim.num_slots}, "
        f"MCS/Layers DL={sim.dl_mcs}(table{sim.dl_mcs_table})/{sim.dl_layers} "
        f"UL={sim.ul_mcs}(table{sim.ul_mcs_table})/{sim.ul_layers}"
    )
    if sim.measurement_gaps:
        mg_slots = sum(1 for v in sim.mg_slot_active if v)
        lines.append(
            f"Measurement gaps={len(sim.measurement_gaps)} config(s), active_slots={mg_slots}"
        )
    else:
        lines.append("Measurement gaps=OFF")
    dl_ctx = sim.ue_power_profile_context_dl
    ul_ctx = sim.ue_power_profile_context_ul
    lines.append(
        f"UE power profile: model={sim.ue_power_model_name}, "
        f"DL={sim.ue_power_dl_profile_id}({'YES' if sim.ue_power_dl_profile_matched else 'NO'}), "
        f"UL-PUSCH={sim.ue_power_ul_pusch_profile_id}({'YES' if sim.ue_power_ul_pusch_profile_matched else 'NO'}), "
        f"UL-PUCCH={sim.ue_power_ul_pucch_profile_id}({'YES' if sim.ue_power_ul_pucch_profile_matched else 'NO'}), "
        f"UL-match={sim.ue_power_ul_profile_match_mode}"
    )
    lines.append(
        "  DL ctx: "
        f"duplex={dl_ctx.get('duplex_mode', sim.duplex_mode)}, "
        f"fr={dl_ctx.get('fr', 'FR1')}, "
        f"Rx/Tx={dl_ctx.get('rx', sim.dl_layers)}/{dl_ctx.get('tx', sim.ul_layers)}, "
        f"UEmaxBW_DL/UL={dl_ctx.get('ue_max_dl_bandwidth_mhz', 0)}/"
        f"{dl_ctx.get('ue_max_ul_bandwidth_mhz', 0)}MHz, "
        f"OpBW_DL/UL={dl_ctx.get('operating_dl_bandwidth_mhz', sim.dl_bandwidth_mhz)}/"
        f"{dl_ctx.get('operating_ul_bandwidth_mhz', sim.ul_bandwidth_mhz)}MHz"
    )
    lines.append(
        "  UL ctx: "
        f"duplex={ul_ctx.get('duplex_mode', sim.duplex_mode)}, "
        f"fr={ul_ctx.get('fr', 'FR1')}, "
        f"Rx/Tx={ul_ctx.get('rx', sim.dl_layers)}/{ul_ctx.get('tx', sim.ul_layers)}, "
        f"UEmaxBW_DL/UL={ul_ctx.get('ue_max_dl_bandwidth_mhz', '-')}/"
        f"{ul_ctx.get('ue_max_ul_bandwidth_mhz', '-')}MHz, "
        f"OpBW_DL/UL={ul_ctx.get('operating_dl_bandwidth_mhz', '-')}/"
        f"{ul_ctx.get('operating_ul_bandwidth_mhz', '-')}MHz"
    )
    lines.append(
        "  UL Tx split: "
        f"base_tx={sim.ue_power_tx}, "
        f"pusch_tx={sim.ue_power_pusch_tx}, "
        f"pucch_tx={sim.ue_power_pucch_tx}"
    )
    lines.append(
        f"UE average power={sim.ue_avg_power:.3f} "
        f"(active_energy={sim.ue_active_energy:.3f}, idle_energy={sim.ue_idle_energy:.3f}, "
        f"total_energy={sim.ue_total_energy:.3f})"
    )

    for direction, recs in (("DL", sim.latency_records_dl), ("UL", sim.latency_records_ul)):
        vals = [float(r.latency_us) for r in recs]
        stats = _calc_latency_stats_ms(vals)
        total_bursts = sum(1 for b in sim.bursts.values() if b.direction == direction)
        if stats is None:
            lines.append(f"{direction} latency: completed=0/{total_bursts}")
            continue
        lines.append(
            f"{direction} latency: completed={len(vals)}/{total_bursts} "
            f"mean={stats['mean_ms']:.3f}ms p50={stats['p50_ms']:.3f}ms "
            f"p90={stats['p90_ms']:.3f}ms p99={stats['p99_ms']:.3f}ms "
            f"min={stats['min_ms']:.3f}ms max={stats['max_ms']:.3f}ms"
        )
    return lines


def run_multi_case(
    cfg: Dict,
    num_cases: int,
    offset_alignment: str,
    run_dir: Optional[Path] = None,
    detail_case_start: int = 1,
    detail_case_end: int = 1,
    detail_case_plot: bool = True,
    detail_case_plot_slots: Optional[int] = None,
    detail_case_plot_slots_per_figure: Optional[int] = None,
) -> Dict[str, Any]:
    if num_cases <= 0:
        raise SimulatorError("num_cases must be > 0")
    if detail_case_start <= 0 or detail_case_end <= 0:
        raise SimulatorError("detail_case_start/detail_case_end must be >= 1")
    if detail_case_start > detail_case_end:
        raise SimulatorError("detail_case_start must be <= detail_case_end")

    summary_lines: List[str] = []

    def emit(msg: str = "") -> None:
        print(msg)
        summary_lines.append(msg)

    base_seed = int(cfg.get("seed", 1))
    offset_rng = random.Random(base_seed + 7919)

    all_dl_latency_us: List[float] = []
    all_ul_latency_us: List[float] = []
    dl_total_bursts = 0
    ul_total_bursts = 0
    dl_completed = 0
    ul_completed = 0

    ue_avg_power_cases: List[float] = []
    config_warning_set: set[str] = set()

    power_keys = [
        "PDCCH",
        "PDSCH",
        "PUCCH",
        "PUSCH",
        "PDCCH+PDSCH",
        "DL_COMBINED",
        "UL_COMBINED",
        "SLEEP_DEEP",
        "SLEEP_LIGHT",
        "SLEEP_MICRO",
        "SLEEP_TRANSITION",
        "MG",
        "SLEEP_TOTAL",
    ]
    power_avg_by_case: Dict[str, List[float]] = {k: [] for k in power_keys}

    emit("=== Multi-Case Run ===")
    emit(f"num_cases={num_cases}, offset_alignment={offset_alignment}")
    emit("Per-case flow offsets are randomized within each flow periodicity.")
    effective_detail_start = max(1, detail_case_start)
    effective_detail_end = min(num_cases, detail_case_end)
    detail_enabled = effective_detail_start <= effective_detail_end
    if detail_enabled:
        emit(
            f"Detailed artifact cases: {effective_detail_start}..{effective_detail_end} "
            f"({'plot on' if detail_case_plot else 'plot off'})"
        )
    else:
        emit("Detailed artifact cases: none (requested range is outside num_cases)")

    progress_step = max(1, min(100, num_cases // 20 if num_cases >= 20 else 1))
    exported_detail_cases: List[int] = []

    for cidx in range(num_cases):
        case_cfg = copy.deepcopy(cfg)
        case_cfg["seed"] = base_seed + cidx
        _randomize_offsets_for_case(case_cfg, offset_rng, offset_alignment)
        case_no = cidx + 1

        sim = NR5GSlotSimulator(case_cfg)
        sim.run()
        sim.compute_ue_power_profile()
        for w in sim.config_warnings:
            config_warning_set.add(w)

        dl_total_bursts += sum(1 for b in sim.bursts.values() if b.direction == "DL")
        ul_total_bursts += sum(1 for b in sim.bursts.values() if b.direction == "UL")
        dl_completed += len(sim.latency_records_dl)
        ul_completed += len(sim.latency_records_ul)

        all_dl_latency_us.extend(float(r.latency_us) for r in sim.latency_records_dl)
        all_ul_latency_us.extend(float(r.latency_us) for r in sim.latency_records_ul)

        ue_avg_power_cases.append(sim.ue_avg_power)

        pb = sim.get_power_breakdown()
        sim_ms = sim.simulation_time_ms if sim.simulation_time_ms > 0.0 else 1.0
        for k in power_keys:
            power_avg_by_case[k].append(pb.get(k, 0.0) / sim_ms)

        if (
            run_dir is not None
            and detail_enabled
            and effective_detail_start <= case_no <= effective_detail_end
        ):
            case_dir = run_dir / f"case{case_no:03d}"
            case_dir.mkdir(parents=True, exist_ok=True)
            sim.export_csv(case_dir / "timeline.csv")
            if detail_case_plot:
                sim.export_graphic(
                    case_dir / "timeline_graphic.png",
                    max_slots=detail_case_plot_slots,
                    slots_per_figure=detail_case_plot_slots_per_figure,
                )
            _write_text_lines(case_dir / "summary.txt", _single_case_summary_lines(sim))
            _write_json(
                case_dir / "conditions.json",
                {
                    "case_index": case_no,
                    "seed": case_cfg.get("seed"),
                    "offset_alignment": offset_alignment,
                    "dl_flows": case_cfg.get("dl_flows", []),
                    "ul_flows": case_cfg.get("ul_flows", []),
                },
            )
            exported_detail_cases.append(case_no)
            emit(f"  case{case_no:03d} detail exported: {case_dir}")

        if ((cidx + 1) % progress_step == 0) or (cidx == 0) or (cidx + 1 == num_cases):
            emit(f"  progress: {cidx + 1}/{num_cases}")

    def _fmt_power_stats(values: List[float]) -> Tuple[float, float, float, float, float]:
        if not values:
            return float("nan"), float("nan"), float("nan"), float("nan"), float("nan")
        s = sorted(values)
        mean_v = sum(values) / len(values)
        p50_v = NR5GSlotSimulator._percentile(s, 50.0)
        p90_v = NR5GSlotSimulator._percentile(s, 90.0)
        p99_v = NR5GSlotSimulator._percentile(s, 99.0)
        return mean_v, p50_v, p90_v, p99_v, s[-1]

    dl_lat_stats = _calc_latency_stats_ms(all_dl_latency_us)
    ul_lat_stats = _calc_latency_stats_ms(all_ul_latency_us)

    if config_warning_set:
        emit("\nConfiguration warnings (deduplicated):")
        for w in sorted(config_warning_set):
            emit(f"  - {w}")

    emit("\n=== Multi-Case Aggregate Summary ===")
    emit(f"cases={num_cases}, offset_alignment={offset_alignment}")

    emit("\nDL Burst Latency (all cases combined):")
    if dl_lat_stats is None:
        emit(f"  completed=0/{dl_total_bursts} (no completed bursts)")
    else:
        emit(f"  completed={dl_completed}/{dl_total_bursts}")
        emit(
            f"  mean={dl_lat_stats['mean_ms']:.3f}ms  p50={dl_lat_stats['p50_ms']:.3f}ms  "
            f"p90={dl_lat_stats['p90_ms']:.3f}ms  p99={dl_lat_stats['p99_ms']:.3f}ms  "
            f"min={dl_lat_stats['min_ms']:.3f}ms  max={dl_lat_stats['max_ms']:.3f}ms"
        )

    emit("\nUL Burst Latency (all cases combined):")
    if ul_lat_stats is None:
        emit(f"  completed=0/{ul_total_bursts} (no completed bursts)")
    else:
        emit(f"  completed={ul_completed}/{ul_total_bursts}")
        emit(
            f"  mean={ul_lat_stats['mean_ms']:.3f}ms  p50={ul_lat_stats['p50_ms']:.3f}ms  "
            f"p90={ul_lat_stats['p90_ms']:.3f}ms  p99={ul_lat_stats['p99_ms']:.3f}ms  "
            f"min={ul_lat_stats['min_ms']:.3f}ms  max={ul_lat_stats['max_ms']:.3f}ms"
        )

    emit("\nUE Average Power over cases:")
    ap_mean, ap_p50, ap_p90, ap_p99, ap_max = _fmt_power_stats(ue_avg_power_cases)
    ap_min = min(ue_avg_power_cases) if ue_avg_power_cases else float("nan")
    emit(
        f"  mean={ap_mean:.3f}  p50={ap_p50:.3f}  p90={ap_p90:.3f}  "
        f"p99={ap_p99:.3f}  min={ap_min:.3f}  max={ap_max:.3f}"
    )

    emit("\nUE Power Breakdown (AvgPower mean over cases):")
    emit("  --------------------------------------------------------")
    emit("  Component                     MeanAvgPower")
    emit("  --------------------------------------------------------")
    detail_name_map = [
        ("PDCCH", "PDCCH only"),
        ("PDSCH", "PDSCH only"),
        ("PUCCH", "PUCCH"),
        ("PUSCH", "PUSCH"),
        ("PDCCH+PDSCH", "PDCCH+PDSCH"),
        ("SLEEP_DEEP", "Sleep-Deep"),
        ("SLEEP_LIGHT", "Sleep-Light"),
        ("SLEEP_MICRO", "Sleep-Micro"),
        ("SLEEP_TRANSITION", "Sleep-Transition"),
        ("MG", "MG"),
    ]
    total_name_map = [
        ("DL_COMBINED", "DL (PDCCH+PDSCH)"),
        ("UL_COMBINED", "UL (PUSCH+PUCCH)"),
        ("SLEEP_TOTAL", "Sleep-Total"),
    ]
    power_mean_map: Dict[str, float] = {}
    for key, label in detail_name_map:
        vals = power_avg_by_case.get(key, [])
        mean_v = (sum(vals) / len(vals)) if vals else 0.0
        power_mean_map[key] = mean_v
        emit(f"  {label:24s} {mean_v:14.3f}")
    emit("  --------------------------------------------------------")
    emit("  Group Totals                   MeanAvgPower")
    emit("  --------------------------------------------------------")
    for key, label in total_name_map:
        vals = power_avg_by_case.get(key, [])
        mean_v = (sum(vals) / len(vals)) if vals else 0.0
        power_mean_map[key] = mean_v
        emit(f"  {label:24s} {mean_v:14.3f}")
    emit("  --------------------------------------------------------")

    aggregate = {
        "num_cases": num_cases,
        "offset_alignment": offset_alignment,
        "detail_case_start": detail_case_start,
        "detail_case_end": detail_case_end,
        "detail_case_effective_start": effective_detail_start if detail_enabled else None,
        "detail_case_effective_end": effective_detail_end if detail_enabled else None,
        "detail_case_exported": exported_detail_cases,
        "dl_completed": dl_completed,
        "dl_total_bursts": dl_total_bursts,
        "ul_completed": ul_completed,
        "ul_total_bursts": ul_total_bursts,
        "dl_latency_ms": dl_lat_stats,
        "ul_latency_ms": ul_lat_stats,
        "ue_avg_power_over_cases": {
            "mean": ap_mean,
            "p50": ap_p50,
            "p90": ap_p90,
            "p99": ap_p99,
            "min": ap_min,
            "max": ap_max,
        },
        "power_mean_avg_over_cases": power_mean_map,
    }
    if run_dir is not None:
        _write_text_lines(run_dir / "multi_case_summary.txt", summary_lines)
        _write_json(run_dir / "multi_case_summary.json", aggregate)
        emit(f"\nAggregate logs saved: {run_dir}")
    return aggregate


def load_config(path: Optional[Path]) -> Dict:
    if path is None:
        # Default example config
        return {
            "duplex_mode": "TDD",
            "tdd_pattern": "DDDSU",
            "scs_khz": 30,
            "bandwidth_mhz": 100,
            "dl_bandwidth_mhz": 100,
            "ul_bandwidth_mhz": 100,
            "simulation_time_ms": 1000,
            "num_cases": 1000,
            "offset_alignment": "unaligned",
            "detail_case_start": 1,
            "detail_case_end": 1,
            "plot_slots_per_figure": 80,
            "seed": 7,
            "dl_mcs": 27,
            "ul_mcs": 27,
            "dl_mcs_table": 2,
            "ul_mcs_table": 2,
            "dl_layers": 4,
            "ul_layers": 2,
            "k0": 0,
            "k1": 2,
            "k2": 2,
            "min_harq_to_dci_retx_slots": 4,
            "min_pusch_to_dci_retx_slots": 4,
            "min_sr_to_ul_grant_slots": 2,
            "min_data_to_dci_us": 0,
            "min_data_to_sr_us": 0,
            "pdsch_processing_capability": 1,
            "downlink_mapping_type": "A",
            "dmrs_additional_position": "pos1",
            "pusch_decode_processing_us": 500,
            "ul_scheduling_mode": "GENIE",
            "sr_resources": {
                "sr_config_mode": "MANUAL",
                "align_flow_id": "",
                "resources": [],
            },
            "measurement_gaps": {
                "mg_config_mode": "MANUAL",
                "configs": [],
            },
            "sleep_mode": "GENIE",
            "cdrx": {
                "cdrx_config_mode": "MANUAL",
                "drx_on_duration_timer": "ms10",
                "drx_inactivity_timer": "ms20",
                "drx_harq_rtt_timer_dl": 112,
                "drx_harq_rtt_timer_ul": 112,
                "drx_retransmission_timer_dl": "sl16",
                "drx_retransmission_timer_ul": "sl16",
                "drx_mac_ce_mode": "OFF",
                "drx_mac_ce_guard_mode": "WAIT_BSR_AFTER_ON_DURATION",
                "drx_mac_ce_once_per_cycle": True,
                "drx_long_cycle": "ms160",
                "drx_start_offset": 0,
                "drx_slot_offset": 0,
                "drx_short_cycle": "ms10",
                "drx_short_cycle_timer": 2,
            },
            "debug_graphic": {
                "show_bsr": True,
                "show_tbs": False,
                "show_arrival_detail": True,
                "show_axis_max_tbs": True,
                "show_drx_timers": True,
                "show_dci_harq_id": True,
                "show_all_harq_timers": False,
            },
            "debug_power": False,
            "ue_max_tx_power_dbm": 23.0,
            "pusch_tx_required_dbm_at_max_rb": 21.0,
            "pucch_tx_required_dbm_at_max_rb": 21.0,
            "ue_power_model": {
                "model": "3GPP_6GR",
                "fr": "FR1",
                "tx": 2,
                "rx": 4,
                "ue_max_dl_bandwidth_mhz": 100,
                "ue_max_ul_bandwidth_mhz": 100,
                "ul_profile_match_mode": "IGNORE_BW",
                "dl_profiles": [],
                "ul_profiles": [],
                "profiles": [],
            },
            "dl_nack_prob": [0.10, 0.01, 0.0, 0.0, 0.0],
            "ul_nack_prob": [0.10, 0.01, 0.0, 0.0, 0.0],
            "overhead_ratio": {
                "D": {"dl": 11.0 / 14.0, "ul": 0.0},
                "S": {"dl": 7.0 / 10.0, "ul": 0.0},
                "U": {"dl": 0.0, "ul": 12.0 / 14.0},
                "F": {"dl": 11.0 / 14.0, "ul": 12.0 / 14.0},
            },
            "dl_flows": [
                {"id": "dl_video", "periodicity_fps": 30, "offset_us": 0, "data_rate_kbps": 5000},
            ],
            "ul_flows": [
                {"id": "ul_camera", "periodicity_fps": 30, "offset_us": 0, "data_rate_kbps": 20000},
            ],
        }

    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Slot-based 5G simulator with DL/UL scheduling and HARQ."
    )
    parser.add_argument(
        "--config",
        type=str,
        default=None,
        help="Path to JSON config. If omitted, built-in demo config is used.",
    )
    parser.add_argument(
        "--max-print-slots",
        type=int,
        default=None,
        help="Print only first N slots in timeline.",
    )
    parser.add_argument(
        "--sim-time-ms",
        type=float,
        default=None,
        help="Simulation duration in ms (overrides config simulation_time_ms/num_slots).",
    )
    parser.add_argument(
        "--ul-scheduling-mode",
        type=str,
        default=None,
        help=(
            "UL scheduling mode. Supported values include: "
            "GENIE (alias IDEAL), SR, SR_MANUAL, "
            "UPLINK_TRAFFIC_ALIGNED_SR (alias SR_ALIGNED), "
            "SR_ALIGN_DRX, ALWAYS_SR (alias SR_ALWAYS)."
        ),
    )
    parser.add_argument(
        "--sr-config-mode",
        type=str,
        default=None,
        help=(
            "SR config mode when UL mode is SR: MANUAL, ALIGN_UL_FLOW (aliases: UL_FLOW_ALIGN/ALIGN_FLOW), "
            "ALIGN_DRX, or ALWAYS."
        ),
    )
    parser.add_argument(
        "--mcs-table",
        type=int,
        choices=[1, 2, 3],
        default=None,
        help="Common MCS table id for both DL and UL (1:64QAM, 2:256QAM, 3:Low-SE 64QAM).",
    )
    parser.add_argument(
        "--dl-mcs-table",
        type=int,
        choices=[1, 2, 3],
        default=None,
        help="DL MCS table id (1:64QAM, 2:256QAM, 3:Low-SE 64QAM; overrides --mcs-table for DL).",
    )
    parser.add_argument(
        "--ul-mcs-table",
        type=int,
        choices=[1, 2, 3],
        default=None,
        help="UL MCS table id (1:64QAM, 2:256QAM, 3:Low-SE 64QAM; overrides --mcs-table for UL).",
    )
    parser.add_argument(
        "--num-cases",
        type=int,
        default=None,
        help="Number of independent cases to run (default from config, built-in default=1000).",
    )
    parser.add_argument(
        "--offset-alignment",
        type=str,
        choices=["aligned", "unaligned"],
        default=None,
        help="Traffic offset randomization mode across DL/UL flows for multi-case runs.",
    )
    parser.add_argument(
        "--detail-case-start",
        type=int,
        default=None,
        help="First case index (1-based, inclusive) to export detailed logs/graphics in multi-case mode.",
    )
    parser.add_argument(
        "--detail-case-end",
        type=int,
        default=None,
        help="Last case index (1-based, inclusive) to export detailed logs/graphics in multi-case mode.",
    )
    parser.add_argument(
        "--csv",
        type=str,
        default=None,
        help="Optional extra export path for slot timeline CSV (run-specific CSV is always saved under out/<run_ts>_<config_name>/).",
    )
    parser.add_argument(
        "--plot",
        type=str,
        default="out/timeline_graphic.png",
        help="Optional extra export path for graphic timeline PNG (run-specific graphic is always saved under out/<run_ts>_<config_name>/). Use --no-plot to disable plotting.",
    )
    parser.add_argument(
        "--plot-slots",
        type=int,
        default=None,
        help="Render only first N slots in graphic timeline.",
    )
    parser.add_argument(
        "--plot-slots-per-figure",
        type=int,
        default=None,
        help="Maximum slots per graphic image before auto-splitting into multiple files.",
    )
    parser.add_argument(
        "--no-plot",
        action="store_true",
        help="Disable graphic timeline export.",
    )
    parser.add_argument(
        "--debug-power",
        action="store_true",
        help="Print PUSCH/PUCCH power calculation details in text timeline.",
    )
    args = parser.parse_args()

    cfg = load_config(Path(args.config) if args.config else None)
    if args.sim_time_ms is not None:
        cfg["simulation_time_ms"] = float(args.sim_time_ms)
    if args.ul_scheduling_mode is not None:
        cfg["ul_scheduling_mode"] = str(args.ul_scheduling_mode).upper()
    if args.sr_config_mode is not None:
        sr_cfg = cfg.get("sr_resources", [])
        if not isinstance(sr_cfg, dict):
            sr_cfg = {
                "resources": sr_cfg if isinstance(sr_cfg, list) else [],
            }
        sr_cfg["sr_config_mode"] = str(args.sr_config_mode).upper()
        cfg["sr_resources"] = sr_cfg
    if args.mcs_table is not None:
        cfg["mcs_table"] = int(args.mcs_table)
    if args.dl_mcs_table is not None:
        cfg["dl_mcs_table"] = int(args.dl_mcs_table)
    if args.ul_mcs_table is not None:
        cfg["ul_mcs_table"] = int(args.ul_mcs_table)
    if args.num_cases is not None:
        cfg["num_cases"] = int(args.num_cases)
    if args.offset_alignment is not None:
        cfg["offset_alignment"] = str(args.offset_alignment).lower()
    if args.detail_case_start is not None:
        cfg["detail_case_start"] = int(args.detail_case_start)
    if args.detail_case_end is not None:
        cfg["detail_case_end"] = int(args.detail_case_end)
    if args.debug_power:
        cfg["debug_power"] = True
    num_cases = int(cfg.get("num_cases", 1000))
    offset_alignment = str(cfg.get("offset_alignment", "unaligned")).lower()
    if offset_alignment not in {"aligned", "unaligned"}:
        raise SimulatorError("offset_alignment must be 'aligned' or 'unaligned'")
    detail_case_start = int(cfg.get("detail_case_start", 1))
    detail_case_end = int(cfg.get("detail_case_end", 1))

    config_stem = Path(args.config).stem if args.config else "default_config"
    run_dir = _make_timestamped_run_dir(Path("out"), config_stem)
    print(f"Run output directory: {run_dir}")
    run_mode = "multi-case" if num_cases > 1 else "single-case"
    _write_json(
        run_dir / "run_conditions.json",
        {
            "run_started_local": datetime.now().isoformat(timespec="seconds"),
            "command": " ".join(sys.argv),
            "mode": run_mode,
            "args": vars(args),
            "effective_config": cfg,
        },
    )

    if num_cases > 1:
        run_multi_case(
            cfg,
            num_cases=num_cases,
            offset_alignment=offset_alignment,
            run_dir=run_dir,
            detail_case_start=detail_case_start,
            detail_case_end=detail_case_end,
            detail_case_plot=(not args.no_plot),
            detail_case_plot_slots=args.plot_slots,
            detail_case_plot_slots_per_figure=args.plot_slots_per_figure,
        )
        if args.csv:
            print(
                "\nNote: --csv path is not used in multi-case mode; "
                f"detailed case CSVs are saved under {run_dir / 'caseXXX'} for requested range."
            )
        if args.plot and args.plot != "out/timeline_graphic.png":
            print(
                "Note: --plot path is not used in multi-case mode; "
                f"detailed case graphics are saved under {run_dir / 'caseXXX'} (unless --no-plot)."
            )
        return

    sim = NR5GSlotSimulator(cfg)
    sim.print_flow_profiles()
    sim.run()
    sim.compute_ue_power_profile()
    sim.print_summary()
    sim.print_timeline(max_slots=args.max_print_slots)
    run_csv_path = run_dir / "timeline.csv"
    sim.export_csv(run_csv_path)
    print(f"\nCSV exported: {run_csv_path}")
    if args.csv:
        out_path = Path(args.csv)
        if out_path != run_csv_path:
            sim.export_csv(out_path)
            print(f"CSV exported (requested path): {out_path}")

    if not args.no_plot:
        run_plot_path = run_dir / "timeline_graphic.png"
        sim.export_graphic(
            run_plot_path,
            max_slots=args.plot_slots,
            slots_per_figure=args.plot_slots_per_figure,
        )
        requested_plot_path = Path(args.plot)
        if requested_plot_path != Path("out/timeline_graphic.png") and requested_plot_path != run_plot_path:
            sim.export_graphic(
                requested_plot_path,
                max_slots=args.plot_slots,
                slots_per_figure=args.plot_slots_per_figure,
            )
    _write_text_lines(run_dir / "single_case_summary.txt", _single_case_summary_lines(sim))
    sim.print_latency_percentiles()
    sim.print_ue_power_summary()


if __name__ == "__main__":
    try:
        main()
    except SimulatorError as exc:
        print(f"ERROR: {exc}")
        sys.exit(1)
