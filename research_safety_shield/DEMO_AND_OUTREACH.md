# 90-Second Demo Script & Outreach Email

## 90-Second Demo Script
- **0:00–0:15 (Hook)**: "LLMs can pilot drones in AirSim, but probabilistic LLM-as-a-Judge filters still crash on ambiguous or adversarial commands."
- **0:15–0:35 (Failure)**: Show `unshielded` flying straight into `tower_1` and breaching the altitude geofence (`SVR = 95%`).
- **0:35–0:65 (Solution)**: Show `cbf_shield` intercepting `moveByVelocityAsync` in real time, smoothly curving around `tower_1` with `0.000` safety violations and `100%` valid task completion.
- **0:65–0:90 (Takeaway)**: Show the 5-seed benchmark table (`0.000` SVR vs `0.545` for `llm_judge`, `1.032` path overhead) and one-command reproduction.

## Outreach Email Draft
**Subject:** Deterministic CBF Safety Shield for LLM-Controlled Drones (AirSim Benchmark)

Hi [Professor / Lab Name],

I am writing to express my interest in a research internship in [Lab Name]. Inspired by recent work on physical safety for LLM-controlled robots (e.g., arXiv:2411.02317), I built a deterministic Control Barrier Function (CBF) runtime safety shield for AirSim's `MultirotorClient` API.

Across 200 multi-seed episodes spanning valid, ambiguous, impossible, and adversarial instructions, the CBF-QP shield reduced safety violations from 95.0% (unshielded) and 54.5% (probabilistic LLM-judge) to **0.0%**, while achieving **100% valid task completion** with only **3.2% path overhead**.

I would love to share the reproducible benchmark and discuss how formal runtime shields can complement your lab's work on [specific lab topic].

Best regards,
[Your Name]
