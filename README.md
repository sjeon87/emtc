# ns-3 (e)MTC and Rel-17 IoT-NTN Module (`emtc`)

Standalone ns-3 `contrib` module implementing 3GPP Rel-13 through Rel-17 enhanced
Machine-Type Communications (eMTC / LTE-M: Cat-M1 and Cat-M2) for both Terrestrial
Networks (TN) and Non-Terrestrial Networks (eMTC NTN / IoT-NTN over LEO and GEO
satellites), without modifying `src/lte`.

## Key Features

- **eMTC PHY & Narrowband Grid (TS 36.211 / TS 36.213)**:
  - 6-PRB narrowband partitioning (1.4/3/5/10/15/20 MHz) with DC PRB skipping and frequency hopping
  - Cat-M1 (6 PRB, 1000-bit max TBS, up to 16QAM) and Cat-M2 (24 PRB, 4008/6968-bit max TBS)
  - CE Mode A (1..32 repetitions) and CE Mode B (4..2048 repetitions, QPSK)
  - HD-FDD Type B (1 ms switching guard) and FD-FDD
  - Chase Combining and Incremental Redundancy soft combining with retuning gap and ICI/ISI error modeling
- **MAC, Scheduler, RLC, RRC & Power Saving**:
  - 4-step CE-level RACH (CE0..CE3) with preamble repetition, collision detection, and CE escalation
  - Pluggable narrowband/repetition/HD-FDD/NTN-aware schedulers (`EmtcRrScheduler`, `EmtcPfScheduler`, `EmtcCeAwareScheduler`)
  - RLC segmentation, out-of-order reassembly, and duplicate SDU suppression
  - C-DRX, eDRX (PTW + cycle), and PSM (`T3324`/`T3412`) with energy/battery-life accounting
  - End-to-end IPv4/UDP/TCP connectivity via `EmtcNetDevice` and `EmtcCoreGateway`
- **Rel-17 eMTC NTN (IoT-NTN / TR 36.763 / TR 38.811)**:
  - Dynamic LEO circular orbit (`LeoCircularOrbitMobilityModel`), static LEO, and GEO (`GeocentricEcefMobilityModel`)
  - Transparent (service + feeder link delay) and Regenerative payloads
  - Direct integration with ns-3 built-in `ThreeGppNTN*PropagationLossModel` and `ConstantSpeedPropagationDelayModel`
  - SIB31 broadcast (ephemeris, Common TA + drift, `K_cell_offset`, `K_mac`, `T317`)
  - GNSS-assisted TA and Doppler pre-compensation with residual CFO/TA modeling
  - LTE eMTC HARQ limits (CE Mode A: up to 10 DL HD-FDD / 8 DL FD-FDD and UL, CE Mode B: 2), per-process HARQ feedback disabling, `K_offset` causal scheduling, `K_mac` TA commands, `T317`/`T318` timers with real OTA SIB31 re-acquisition, elevation RLF, and 256 ms max continuous UL transmission segmentation

## Usage

Place this repository at `contrib/emtc` inside an ns-3 tree:

```bash
./ns3 configure --enable-examples --enable-tests
./ns3 build emtc
./test.py -s emtc
./test.py -s emtc-ntn
./ns3 run "emtc-ntn-leo-geo-example --orbit=geo --payload=transparent --harqFeedback=false"
```
