# Smart Elevator Simulator (C)

A terminal elevator simulator written in **pure C** (`elevator.c`, one file, no libraries) that compares four ways of running the same lift:

| Mode | Goal |
|---|---|
| **Standard** | Classic up/down sweep (collective control) |
| **Time-efficient** | Minimum average passenger time, electricity ignored |
| **Money-saving** | Minimum electricity, time ignored |
| **Balanced** | The knee between the two extremes |

For each mode it prints the **exact stop-by-stop sequence** (who gets out, who gets in, load, time, cost), then reports time saved per person, money saved or spent, and the effect of the three real-world power effects: **counterweight balance, startup surge and standby power**.

## Run in the terminal
```bash
gcc -O2 -o elevator elevator.c
./elevator              # interactive: floors -> people per floor (up/down) -> capacity
./elevator --demo       # built-in 10-floor scenario
./elevator --demo 7 --people   # other seed + per-passenger times
```
Add `-DUSE_RUPEE_SYMBOL` when compiling to print the rupee sign instead of `Rs`.

## Web app (Streamlit-style, still C)
`docs/index.html` is a single file: the **same `elevator.c`** compiled to WebAssembly and embedded in the page, with a form-based UI, charts and an animated lift replay. No server, no backend.

Publish it free on GitHub Pages:
1. Push this folder to a public GitHub repo.
2. Repo **Settings -> Pages -> Build and deployment -> Deploy from a branch -> `main` / `/docs`**.
3. Your link: `https://<your-username>.github.io/<repo-name>/`

Rebuild after changing `elevator.c`: `pip install ziglang && ./build_web.sh`

## Assumptions (edit the `#define`s at the top of `elevator.c`)
- 10 s per floor, 30 s per stop (door open + boarding + door close), Rs 1 per floor at a balanced load.
- **Counterweight**: balanced at 45% load. Cost per floor = Rs 1 x (1 + 0.8 x max(0, direction x (load% - 45%))). Empty going down = Rs 1.36, full going up = Rs 1.44, no regeneration.
- **Startup surge**: +Rs 0.50 per motor start, so one-floor hops are poor value.
- **Standby**: lights 40 W + fan 50 W + display 40 W + controller 70 W = 200 W, scaled so a 6 kW moving motor = Rs 0.10/s. Standard and Time-efficient stay on 24x7; Money-saving drops to 40 W after 30 s idle; Balanced to 110 W after 90 s idle.
- Everyone presses the button at t = 0 and the car starts at Ground. The smart modes use destination dispatch. A passenger's time is the moment the car reaches their floor.

## How it works
Standard is a deterministic SCAN simulation. The three smart modes run a beam-search planner over the order of stops and over who boards where, with a different objective each. If the planner cannot beat Standard on its own objective it keeps the Standard route, so a smart mode is never worse than Standard at its own goal. Very large scenarios (hundreds of people on 40 floors) may fall back to Standard.
