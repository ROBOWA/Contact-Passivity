# Separate enlarged-upper-capacity scenario

The user authorized an independent 200 mm-diameter scenario with a larger upper
controller capacity. The initial available controller bank remains **3 J** and
B_H remains **0.0042 J**. With E_min = 1 J, initial E_c is **4 J** in both cases.
The legacy configuration has b_E capacity 3 J (E_c cap 4 J); the separate C8
configuration has b_E capacity **8 J** (E_c cap **9 J**). Setting an upper cap is
not a transfer or initial credit. No existing accepted run/config is overwritten.

`DemoConfig.b_E_cap_J=None` preserves the legacy cap. The opt-in value 8 is
converted by `controller_energy_cap` to the absolute cap 9. The initializer
continues to install the same physical/controller/actuator snapshot with the
same actual initial balances; only the upper-overflow boundary differs.

Focused wiring, ledger and paid-Recover contracts are in
`tests/test_stage8_capacity.py`. They demonstrate:

- Identical initialized native state, previous actual torque, E_c = 4,
  b_E = 3, B_H = 0.0042, and H cap = 0.006; no initial work or refill.
- Capacity cannot be nonfinite or below the initial available balance.
- Identical signed actuator work and zero credits produce retained energy
  only through reduced physical upper spill. No energy appears at configuration.
  For a test work sequence -2, -4, +1 J, old/new ending E_c are 3/8 J and
  upper spills are 6/1 J; the 5 J storage difference is exactly avoided spill.
- A lower-bank violation is still reported with its negative value, without
  clipping. Extra upper room cannot fund an unaffordable whole recovery.
- Paid refill still subtracts from the current controller bank, adds the same
  amount to B_H, respects the existing rate/reserve/cap checks and stops on
  independently known recontact. A 30 microjoule test jump conserves the sum.
- Recovery admission rebases both the next increment and the full remaining
  refill while retaining E_c cap 9, E_min 1 and H cap 0.006. The source is
  unchanged, and the actual current controller bank pays each hypothetical jump.

These are component/wiring contracts, not new robot experiments or physical
recovery certificates. The initializer unit fixture does not advance a robot;
actual native trajectories and recovery admission must pass the continuous
scenario's original-model and successor checks separately.

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m pytest tests/test_stage8_capacity.py tests/test_paid_recovery.py tests/test_demo_recovery.py -q
```

Result at the gate: **78 passed in 0.35 s**. The new physical run and its actual
retained gravity/actuator work, spill, minimum banks, modes and visual outputs
must be reported independently; this test result does not claim that run passed.
