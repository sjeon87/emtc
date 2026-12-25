.. include:: replace.txt
.. highlight:: cpp

3GPP (e)MTC and IoT-NTN Module (``emtc``)
-----------------------------------------

This module implements 3GPP Rel-13 through Rel-17 enhanced Machine-Type Communications
(eMTC / LTE-M: Cat-M1 and Cat-M2) for both Terrestrial Networks (TN) and Non-Terrestrial
Networks (eMTC NTN / IoT-NTN over LEO and GEO satellites) under ``contrib/emtc``.

Model Description
*****************

The ``emtc`` module provides a standalone RAN stack and lightweight IPv4 Core/Gateway
(``EmtcCoreGateway``) that interoperates directly with ns-3's ``spectrum``, ``propagation``,
``mobility``, ``antenna``, ``internet``, and ``applications`` modules without modifying
``src/lte``.

Design
======

Physical Layer (PHY)
####################

* **Narrowband Grid & Frequency Hopping (TS 36.211 Sec. 6.2.7, 6.4.1)**: Partitions LTE
  carriers (6, 15, 25, 50, 75, or 100 PRBs) into ``floor(N_RB / 6)`` 6-PRB narrowbands,
  skipping the center DC PRB for odd carrier bandwidths (15 and 75 PRBs). Supports
  inter-subframe narrowband frequency hopping with RF retuning gap overhead modeling.
* **UE Categories & Duplexing**: Supports Rel-13 **Cat-M1** (1.4 MHz / 6 PRB, max TBS
  1000 bits, up to 16QAM) and Rel-14 **Cat-M2** (5 MHz / 24 PRB wideband, max DL TBS
  4008 bits, max UL TBS 6968 bits), in both Half-Duplex FDD Type B (``HD_FDD`` with 1 ms
  TX/RX switching guard) and Full-Duplex FDD (``FD_FDD``).
* **Coverage Enhancement (CE) & Repetition Combining (TS 36.213)**: Implements **CE Mode A**
  (1..32 repetitions) and **CE Mode B** (4..2048 repetitions, QPSK only) with Chase
  Combining and Incremental Redundancy soft-combining in ``EmtcErrorModel``.

MAC, Scheduler, RLC, and RRC
############################

* **4-Step CE-Level RACH**: RSRP-based selection across CE0..CE3, preamble repetition,
  preamble collision detection at eNB, NTN-scaled RAR window and contention resolution
  timers, and automatic CE-level escalation on timeout.
* **Schedulers**: Narrowband-, repetition-, HD-FDD-, and NTN-aware cross-subframe
  schedulers: ``EmtcRrScheduler`` (Round-Robin), ``EmtcPfScheduler`` (Proportional Fair),
  and ``EmtcCeAwareScheduler`` (CE-level and HARQ-retx prioritized).
* **RLC Segmentation & Reassembly**: ``EmtcRlc`` segments arbitrary-size IP packets into
  Cat-M1/Cat-M2 transport blocks and supports out-of-order HARQ reassembly.
* **Power Saving Modes**: ``EmtcPowerSavingModel`` implements C-DRX, Idle eDRX (PTW +
  cycle), and PSM (``T3324`` Active Timer + ``T3412`` Extended TAU Timer) with current/energy
  accounting and battery-life projection.

Rel-17 eMTC NTN (IoT-NTN) Extensions
####################################

* **Orbits & Payloads**: Supports dynamic LEO circular orbits
  (``LeoCircularOrbitMobilityModel``), static LEO snapshots, and GEO satellites
  (``GeocentricEcefMobilityModel``) with both **Transparent** (service + feeder link delay)
  and **Regenerative** (service link delay only) payload architectures.
* **3GPP TR 38.811 Channel Integration**: ``EmtcNtnHelper`` wires ns-3's built-in
  ``ThreeGppNTN*PropagationLossModel`` (DenseUrban, Urban, Suburban, Rural),
  ``ThreeGppNTN*ChannelConditionModel``, and ``ConstantSpeedPropagationDelayModel``.
* **SIB31 & GNSS Pre-Compensation**: ``EmtcNtnModel`` builds Rel-17 SIB31 parameters
  (ephemeris state vector, Common TA + drift rate, ``K_cell_offset``, ``K_mac``, ``T317``)
  and models UE GNSS-assisted Timing Advance and Doppler pre-compensation with configurable
  GNSS/oscillator residual errors and OFDM ICI/ISI penalties.
* **Long-RTT HARQ & UL Segmentation**: Supports LTE eMTC HARQ process limits (up to **10**
  for DL CE Mode A HD-FDD, **8** for DL CE Mode A FD-FDD and UL CE Mode A, **2** for CE Mode B), per-process
  **HARQ feedback disabling** to eliminate GEO HARQ stalling, ``K_offset`` causal UL
  scheduling, ``K_mac``-delayed TA commands, ``T317``/``T318`` UL synchronization validity
  timers with real over-the-air SIB31 re-acquisition, elevation-angle visibility/RLF
  detection, and Rel-17 **256 ms maximum continuous UL transmission** segmentation with
  re-sync gaps.

Scope and Limitations
=====================

* Frame timing operates at 1 ms subframe granularity; intra-subframe symbol retuning gaps
  are modeled via an effective SINR overhead penalty.
* Core network connectivity is provided by ``EmtcCoreGateway`` (IPv4 static routing over
  a point-to-point backhaul) rather than full GTP-U EPC tunneling.

Usage
*****

Examples
========

* ``emtc-tn-basic-example``: Terrestrial Cat-M1/Cat-M2 multi-UE scenario with RACH and PSM.
* ``emtc-ntn-leo-geo-example``: Configurable LEO-600/LEO-1200/GEO NTN scenario comparing
  Transparent/Regenerative payloads, GNSS pre-compensation, and HARQ feedback disabling.
* ``emtc-coverage-comparison-example``: Side-by-side TN CE Mode A/B vs LEO/GEO NTN benchmark.

Validation
**********

Run the unit and system test suites with::

    ./test.py -s emtc
    ./test.py -s emtc-ntn
