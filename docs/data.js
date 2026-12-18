/* ==========================================================================
   Nav2 vs. Alpamayo · Data layer
   Every number, caption and scenario description below is transcribed
   verbatim from the paper (pdf_extracted.json) and its curated figure set.
   ========================================================================== */

window.PAPER_DATA = {
  abstract:
    "Vision-Language-Action (VLA) models aim to guide autonomous robots directly from RGB observations and natural-language instructions without requiring prebuilt maps. NVIDIA recently introduced Alpamayo 2 Edge for Robotics and reported strong results on indoor route-following and object-goal navigation benchmarks. However, independent closed-loop evaluations comparing foundation VLA navigation against conventional modular stacks in realistic robotic setups remain limited. To this end, this paper presents an empirical comparison of zero-shot Alpamayo, Alpamayo wrapped with a reactive LiDAR safety shield (Alpamayo + shield), and a modular ROS 2 Nav2 baseline across two legged robots (the Unitree G1 humanoid and the Unitree Go2 quadruped), two simulators (MuJoCo and NVIDIA IsaacSim), two reconstructed buildings, six routes, and five unmapped obstacle scenarios across 540 closed-loop simulations, including 360 default-camera runs and 180 G1 camera-configuration runs. Under default cameras and a 0.60 m collision-free criterion, Nav2 achieved 76.7% success with zero falls, whereas Alpamayo reached 6.7% and collided in 70.8% of runs. Adding Nav2's reactive LiDAR shield worsened results, dropping success to 4.2% while increasing collisions and falls. Matching the G1 camera to Alpamayo's benchmark setup raised success from 8.3% to 43.3%, still below Nav2 (70.0%), and relaxing the arrival radius up to 5.0 m showed the same conclusions. These results favor modular navigation for the mapped indoor routes evaluated and demonstrate how aggregate success rates can conceal regressions, physical collisions, and sensitivity to deployment configurations.",

  takeaways: [
    {
      label: "What was tested",
      text:
        "540 closed-loop simulations comparing zero-shot Alpamayo 2.6B, Alpamayo with a reactive LiDAR safety shield, and a modular ROS 2 Nav2 stack across two legged robots (Unitree G1, Go2), two simulators (MuJoCo, IsaacSim), two Real2Sim campus buildings, six routes, and five unmapped-obstacle scenarios (S0–S4)."
    },
    {
      label: "What happened",
      text:
        "Nav2 reached 76.7% collision-free success (92/120) with zero falls, versus 6.7% (8/120) for zero-shot Alpamayo, which collided in 70.8% of runs. The reactive shield degraded performance to 4.2% PASS and 9 falls. Matching the G1 camera to the benchmark setup raised Alpamayo from 8.3% to 43.3%, still below Nav2's 70.0%."
    },
    {
      label: "Why it matters",
      text:
        "Zero-shot VLA navigation is highly sensitive to camera mounting and embodiment; passive safety filters without replanning can hurt more than help; and relaxed arrival oracles (up to 5 m) conceal serious collisions. Reports should foreground collision-free success and case-level agreement."
    }
  ],

  atAGlance: [
    {
      value: "76.7% vs. 6.7%",
      label: "PASS Rate",
      detail: "Nav2 vs. Alpamayo (120 runs each)",
      accent: "dual"
    },
    {
      value: "540",
      label: "Controlled Runs",
      detail: "2 robots, 2 simulators, 2 buildings",
      accent: "slate"
    },
    {
      value: "8.3% → 43.3%",
      label: "Camera Jump",
      detail: "G1 benchmark camera (Nav2: 70.0%)",
      accent: "emerald"
    },
    {
      value: "70.8% → 75.8%",
      label: "Shield Collisions",
      detail: "Reactive LiDAR shield (5 → 9 falls)",
      accent: "violet"
    }
  ],

  keyFindings: [
    {
      value: "11.5×",
      label: "Higher Success",
      detail: "Nav2 reaches 76.7% PASS vs. 6.7% for zero-shot Alpamayo.",
      accent: "blue"
    },
    {
      value: "70.8% → 75.8%",
      label: "Shield Backfires",
      detail: "A reactive LiDAR shield raises collisions and falls (5 → 9).",
      accent: "violet"
    },
    {
      value: "8.3% → 43.3%",
      label: "5× Camera Sensitivity",
      detail: "Matching the G1 benchmark camera lifts PASS, still below Nav2's 70.0%.",
      accent: "green"
    }
  ],

  figures: {
    architecture: {
      src: "assets/img/fig1_architecture.png",
      title: "Closed-loop architecture of the three evaluated navigation approaches",
      caption: "Closed-loop architecture of the three evaluated navigation approaches.",
      alt:
        "Diagram of the closed-loop architecture for Nav2, zero-shot Alpamayo2-Edge and Alpamayo with a reactive LiDAR shield."
    },
    fig2: {
      caption:
        'The two articulated robotic embodiments evaluated in our study, rendered inside our simulated campus environments: (a) the Unitree G1 humanoid in "uni_mainfloor" and (b) the Unitree Go2 quadruped in "uni_hall".',
      items: [
        {
          src: "assets/img/fig2a_g1_uni_mainfloor.webp",
          label: "Fig. 2(a) · Unitree G1 in uni_mainfloor",
          alt: "Unitree G1 humanoid rendered inside the uni_mainfloor simulated corridor environment."
        },
        {
          src: "assets/img/fig2b_go2_uni_hall.webp",
          label: "Fig. 2(b) · Unitree Go2 in uni_hall",
          alt: "Unitree Go2 quadruped rendered inside the uni_hall simulated atrium."
        }
      ]
    },
    fig3: {
      caption:
        'Reconstructed indoor campus environments used in our evaluation. Top row: ceiling-cutaway 3D views showing the full spatial layout of "uni_mainfloor" (a) and "uni_hall" (b). Bottom row: eye-level interior views illustrating the constrained corridor geometry with lateral furniture in "uni_mainfloor" (c) and the wide, multi-zone open atrium featuring wooden bleachers and expansive glass facades in "uni_hall" (d).',
      items: [
        {
          src: "assets/img/fig3a_uni_mainfloor_cutaway.webp",
          label: "Fig. 3(a) · uni_mainfloor ceiling-cutaway",
          alt: "Ceiling-cutaway 3D view of the full uni_mainfloor environment layout."
        },
        {
          src: "assets/img/fig3b_uni_hall_cutaway.webp",
          label: "Fig. 3(b) · uni_hall ceiling-cutaway",
          alt: "Ceiling-cutaway 3D view of the full uni_hall environment layout."
        },
        {
          src: "assets/img/fig3c_uni_mainfloor_corridor.webp",
          label: "Fig. 3(c) · uni_mainfloor eye-level corridor",
          alt: "Eye-level view of the constrained uni_mainfloor corridor with lateral furniture."
        },
        {
          src: "assets/img/fig3d_uni_hall_atrium.webp",
          label: "Fig. 3(d) · uni_hall eye-level atrium",
          alt: "Eye-level view of the wide multi-zone uni_hall atrium with wooden bleachers and glass facades."
        }
      ]
    },
    fig7: {
      caption:
        'The six stratified evaluation routes overlaid on orthographic top-down architectural views of "uni_mainfloor" (a) and "uni_hall" (b). Each route is shown with its nominal obstacle-free path, direction of travel, start position (circle), and target destination (star).',
      items: [
        {
          src: "assets/img/fig7a_uni_mainfloor_routes.webp",
          label: "Fig. 7(a) · uni_mainfloor routes (M1–M3)",
          alt: "Six evaluation routes overlaid on orthographic top-down view of uni_mainfloor."
        },
        {
          src: "assets/img/fig7b_uni_hall_routes.webp",
          label: "Fig. 7(b) · uni_hall routes (H1–H3)",
          alt: "Six evaluation routes overlaid on orthographic top-down view of uni_hall."
        }
      ]
    },
    fig5: {
      src: "assets/img/fig5_arrival_sensitivity.png",
      title: "Sensitivity to relaxing the arrival radius R (PASS, ARR, OSR)",
      caption:
        "Sensitivity of (a) Collision-Free Success (PASS), (b) Arrival Rate (ARR), and (c) Oracle Success Rate (OSR) to relaxing the arrival radius R from 0.6 m to 5.0 m across the 120 default-camera executions per approach. Each step marks an observed closest or final distance to the goal, and right-hand labels report the percentages at 5.0 m.",
      alt: "Three-panel line plot showing PASS, ARR and OSR versus arrival radius from 0.6 m to 5.0 m for Nav2, Alpamayo and Alpamayo with shield."
    },
    fig6: {
      src: "assets/img/fig6_trajectories_s0_s1.webp",
      title: "Top-down trajectories, toilets → rear_entry in uni_hall (S0 vs S1)",
      caption:
        'Top-down trajectories on the toilets → rear_entry route in "uni_hall" for the Unitree G1 in IsaacSim under S0 (clean, top row) and S1 (rotated seat shown in red, bottom row). Concentric circles around the goal denote the 0.6 m, 3.0 m, and 5.0 m arrival radii; black dots mark the final recorded pose, white diamonds mark the closest approach when the robot subsequently drifted away, and red crosses mark the first physical contact.',
      alt: "Top-down trajectory comparison for Nav2, Alpamayo and Alpamayo with shield on the toilets to rear_entry route in uni_hall under S0 and S1."
    }
  },

  setup: {
    axes: [
      {
        index: "01",
        title: "Controllers",
        subtitle: "3 evaluated configurations",
        chips: ["Config 1 · Nav2", "Config 2 · Alpamayo zero-shot", "Config 3 · Alpamayo + shield"],
        note:
          "Nav2: RKO-LIO + slam_toolbox (G1) / Point-LIO + AMCL (Go2), NavFn costmap planner, Regulated Pure Pursuit, nav2_collision_monitor. Alpamayo: 2.44B Cosmos 3 Edge vision-language backbone + 200M action expert, 10 flow-matching steps, 8 waypoints from an RGB buffer and deterministic A*-path route prompt. Shield: same reactive collision monitor on /cmd_vel_safe, no replanning or policy feedback."
      },
      {
        index: "02",
        title: "Embodiments",
        subtitle: "2 legged robots",
        chips: ["Unitree G1 humanoid", "Unitree Go2 quadruped"],
        note:
          "G1: 1.32 m tall, footprint radius 0.34 m, RL walking policy, default head camera 1.18 m at −10° pitch, 320×240; executed HFOV 87.2° in IsaacSim and 57.8° in MuJoCo (MuJoCo default 45° vertical FOV). Go2: 0.40 m tall, footprint radius 0.36 m, camera ≈0.38 m high, 320×240; executed HFOV 57.8° in MuJoCo and 87.2° in IsaacSim."
      },
      {
        index: "03",
        title: "Simulators",
        subtitle: "2 physics engines",
        chips: ["MuJoCo", "NVIDIA IsaacSim"],
        note:
          "MuJoCo uses fast rigid-body physics with OpenGL/EGL rendering; IsaacSim uses PhysX articulation and RaytracedLighting. The same ROS 2 Humble stack and deterministic test cases run in both."
      },
      {
        index: "04",
        title: "Real2Sim Digital Twins",
        subtitle: "2 reconstructed buildings · 70 routes",
        chips: ["uni_mainfloor · 28 routes", "uni_hall · 42 routes"],
        note:
          "uni_mainfloor: long narrow institutional corridor (~65 m) with oak-paneled walls, doorways, planters, staircases, lounge seating and a vending-machine alcove. uni_hall: wide multi-zone public atrium with reception counter, wooden bleachers, cafeteria round tables, lounge sofas, vending machines, recycling stations and glass facades."
      },
      {
        index: "05",
        title: "Perturbation Suite",
        subtitle: "5 unmapped obstacle scenarios · 6 stratified routes",
        chips: ["S0 Clean", "S1 Rotated seating", "S2 Chicane", "S3 Low/slim profile", "S4 Partial blockage"],
        note:
          "6 stratified routes (3 per building, 6.9 m to 48.4 m) × 5 scenarios = 30 test cases. Obstacle poses are fixed-seed and validated on occupancy eroded by 0.36 m + 0.08 m margin. Natural-language instructions never mention the S1–S4 obstacles."
      }
    ],
    protocol: [
      { big: "2 Robots", small: "Unitree G1 humanoid & Go2 quadruped" },
      { big: "2 Simulators", small: "MuJoCo & NVIDIA IsaacSim" },
      { big: "2 Real2Sim Buildings", small: "Main Floor corridor & Hall atrium" },
      { big: "540 Runs", small: "5 scenarios × 6 routes · 360 default + 180 camera" }
    ],
    envTabs: [
      {
        id: "robots",
        label: "Robots & Simulators",
        layout: "two",
        items: [
          {
            src: "assets/img/fig2a_g1_uni_mainfloor.webp",
            label: "Fig. 2(a) · Unitree G1 humanoid in uni_mainfloor",
            caption: "Unitree G1 humanoid rendered inside the reconstructed uni_mainfloor corridor.",
            alt: "Unitree G1 humanoid in uni_mainfloor."
          },
          {
            src: "assets/img/fig2b_go2_uni_hall.webp",
            label: "Fig. 2(b) · Unitree Go2 quadruped in uni_hall",
            caption: "Unitree Go2 quadruped rendered inside the reconstructed uni_hall atrium.",
            alt: "Unitree Go2 quadruped in uni_hall."
          }
        ],
        caption: 'The two articulated robotic embodiments evaluated in our study, rendered inside our simulated campus environments: (a) the Unitree G1 humanoid in "uni_mainfloor" and (b) the Unitree Go2 quadruped in "uni_hall".'
      },
      {
        id: "buildings",
        label: "Building Cutaways",
        layout: "grid4",
        items: [
          {
            src: "assets/img/fig3a_uni_mainfloor_cutaway.webp",
            label: "Fig. 3(a) · uni_mainfloor cutaway",
            caption: 'Ceiling-cutaway 3D view showing the full spatial layout of "uni_mainfloor" (a).',
            alt: "uni_mainfloor ceiling-cutaway 3D view."
          },
          {
            src: "assets/img/fig3b_uni_hall_cutaway.webp",
            label: "Fig. 3(b) · uni_hall cutaway",
            caption: 'Ceiling-cutaway 3D view showing the full spatial layout of "uni_hall" (b).',
            alt: "uni_hall ceiling-cutaway 3D view."
          },
          {
            src: "assets/img/fig3c_uni_mainfloor_corridor.webp",
            label: "Fig. 3(c) · uni_mainfloor corridor",
            caption: 'Eye-level interior view showing the constrained corridor geometry with lateral furniture in "uni_mainfloor" (c).',
            alt: "uni_mainfloor eye-level corridor view."
          },
          {
            src: "assets/img/fig3d_uni_hall_atrium.webp",
            label: "Fig. 3(d) · uni_hall atrium",
            caption: 'Eye-level interior view showing the wide, multi-zone open atrium featuring wooden bleachers and expansive glass facades in "uni_hall" (d).',
            alt: "uni_hall eye-level open atrium view."
          }
        ],
        caption:
          'Reconstructed indoor campus environments used in our evaluation. Top row: ceiling-cutaway 3D views showing the full spatial layout of "uni_mainfloor" (a) and "uni_hall" (b). Bottom row: eye-level interior views illustrating the constrained corridor geometry with lateral furniture in "uni_mainfloor" (c) and the wide, multi-zone open atrium featuring wooden bleachers and expansive glass facades in "uni_hall" (d).'
      },
      {
        id: "routes",
        label: "Route Overlays",
        layout: "two-uneven",
        items: [
          {
            src: "assets/img/fig7a_uni_mainfloor_routes.webp",
            label: "Fig. 7(a) · uni_mainfloor routes M1–M3",
            caption:
              "uni_mainfloor routes: M1 vending_machines → storage_room (16.8 m); M2 lounge → storage_room (33.4 m); M3 vending_machines → entrance (48.4 m).",
            alt: "uni_mainfloor routes M1 to M3 overlaid on orthographic top-down view."
          },
          {
            src: "assets/img/fig7b_uni_hall_routes.webp",
            label: "Fig. 7(b) · uni_hall routes H1–H3",
            caption:
              "uni_hall routes: H1 bleachers → reception (6.9 m); H2 toilets → rear_entry (18.5 m); H3 vending_machines → reception (26.7 m).",
            alt: "uni_hall routes H1 to H3 overlaid on orthographic top-down view."
          }
        ],
        caption:
          'The six stratified evaluation routes overlaid on orthographic top-down architectural views of "uni_mainfloor" (a) and "uni_hall" (b). Each route is shown with its nominal obstacle-free path, direction of travel, start position (circle), and target destination (star).'
      }
    ]
  },

  routes: [
    { id: "M1", env: "uni_mainfloor", start: "vending_machines", goal: "storage_room", length_m: 16.8 },
    { id: "M2", env: "uni_mainfloor", start: "lounge", goal: "storage_room", length_m: 33.4 },
    { id: "M3", env: "uni_mainfloor", start: "vending_machines", goal: "entrance", length_m: 48.4 },
    { id: "H1", env: "uni_hall", start: "bleachers", goal: "reception", length_m: 6.9 },
    { id: "H2", env: "uni_hall", start: "toilets", goal: "rear_entry", length_m: 18.5 },
    { id: "H3", env: "uni_hall", start: "vending_machines", goal: "reception", length_m: 26.7 }
  ],

  /* ------------------------------------------------------------------------
     RQ1 / RQ2 results (Tables 3–6)
     ------------------------------------------------------------------------ */
  overall: {
    caption: "Overall navigation performance of Nav2 and Alpamayo across the 120 default-camera test cases.",
    columns: [
      "Approach",
      "Runs",
      "PASS % (n)",
      "ARR % (n)",
      "COLL % (n)",
      "Falls n (%)",
      "SPL Mean",
      "Err (m) Mean / med.",
      "Time / Pace (s / s m⁻¹)",
      "Jerk (m/s³)",
      "Osc. (rad/m)"
    ],
    rows: [
      {
        approach: "Nav2",
        role: "nav2",
        runs: 120,
        pass: "76.7 (92)",
        passPct: 76.7,
        arr: "82.5 (99)",
        arrPct: 82.5,
        coll: "5.8 (7)",
        collPct: 5.8,
        falls: "0 (0.0)",
        spl: 0.76,
        err: "3.79 / 0.18",
        timePace: "82.2 / 3.66",
        jerk: 2.05,
        osc: 0.77
      },
      {
        approach: "Alpamayo",
        role: "alpamayo",
        runs: 120,
        pass: "6.7 (8)",
        passPct: 6.7,
        arr: "12.5 (15)",
        arrPct: 12.5,
        coll: "70.8 (85)",
        collPct: 70.8,
        falls: "5 (4.2)",
        spl: 0.08,
        err: "13.29 / 11.91",
        timePace: "156.0 / 7.22",
        jerk: 3.36,
        osc: 1.67
      }
    ],
    chart: {
      series: [
        { key: "nav2", name: "Nav2", color: "#0071e3" },
        { key: "alpamayo", name: "Alpamayo Zero-Shot", color: "#d93829" }
      ],
      categories: [
        {
          label: "PASS %",
          sub: "Collision-free success",
          values: { nav2: 76.7, alpamayo: 6.7 },
          display: { nav2: "76.7%", alpamayo: "6.7%" }
        },
        {
          label: "ARR %",
          sub: "Arrival rate",
          values: { nav2: 82.5, alpamayo: 12.5 },
          display: { nav2: "82.5%", alpamayo: "12.5%" }
        },
        {
          label: "COLL %",
          sub: "≥1 physical contact",
          values: { nav2: 5.8, alpamayo: 70.8 },
          display: { nav2: "5.8%", alpamayo: "70.8%" }
        },
        {
          label: "SPL × 100",
          sub: "Path efficiency (mean)",
          values: { nav2: 76, alpamayo: 8 },
          display: { nav2: "0.76", alpamayo: "0.08" }
        }
      ]
    },
    facts: [
      "86 cases had different verdicts: 85 favored Nav2, 1 favored Alpamayo; 7 of 8 Alpamayo passes were also Nav2 passes.",
      "Matched 12 both-arrived cases: Nav2 81.1 s (3.78 s/m) vs. Alpamayo 157.1 s (7.66 s/m); Nav2 faster in 10/12.",
      "S0 baseline: Alpamayo collided 17/24 runs (70.8%) and passed 1; Nav2 had 23/24 zero-collision runs.",
      "Strict oracle excluded 7 arrivals for each approach (Alpamayo 46.7% of arrivals vs. Nav2 7.1%).",
      "78 of 85 Alpamayo collisions failed to arrive; Nav2 was closer in 106/120 runs (median 0.18 vs. 11.91 m), smoother in jerk (117/120) and heading oscillation (114/120).",
      "Nav2 delivers 11.45× higher collision-free completion, 12.21× fewer collisions, 0 vs. 5 falls, 9.50× higher path efficiency, and ~2× faster pace (3.66 vs. 7.22 s/m)."
    ]
  },

  byRobot: {
    caption: "Navigation performance by robotic embodiment across the 60 test cases per platform (RQ1.2).",
    columns: [
      "Approach",
      "Robot",
      "PASS % (n)",
      "ARR % (n)",
      "COLL % (n)",
      "Falls n (%)",
      "SPL Mean",
      "Err (m) Mean / med.",
      "Time / Pace (s / s m⁻¹)",
      "Jerk (m/s³)",
      "Osc. (rad/m)"
    ],
    rows: [
      { approach: "Nav2", role: "nav2", robot: "G1", pass: "70.0 (42)", passPct: 70.0, arr: "78.3 (47)", arrPct: 78.3, coll: "6.7 (4)", collPct: 6.7, falls: "0 (0.0)", spl: 0.69, err: "4.23 / 0.19", timePace: "93.2 / 3.99", jerk: 3.3, osc: 1.04 },
      { approach: "Alpamayo", role: "alpamayo", robot: "G1", pass: "8.3 (5)", passPct: 8.3, arr: "18.3 (11)", arrPct: 18.3, coll: "83.3 (50)", collPct: 83.3, falls: "3 (5.0)", spl: 0.12, err: "12.64 / 9.30", timePace: "193.3 / 7.11", jerk: 3.69, osc: 1.81 },
      { approach: "Nav2", role: "nav2", robot: "Go2", pass: "83.3 (50)", passPct: 83.3, arr: "86.7 (52)", arrPct: 86.7, coll: "5.0 (3)", collPct: 5.0, falls: "0 (0.0)", spl: 0.83, err: "3.34 / 0.16", timePace: "72.2 / 3.37", jerk: 0.8, osc: 0.5 },
      { approach: "Alpamayo", role: "alpamayo", robot: "Go2", pass: "5.0 (3)", passPct: 5.0, arr: "6.7 (4)", arrPct: 6.7, coll: "58.3 (35)", collPct: 58.3, falls: "2 (3.3)", spl: 0.05, err: "13.95 / 13.80", timePace: "53.4 / 7.54", jerk: 3.03, osc: 1.53 }
    ],
    chart: {
      series: [
        { key: "nav2", name: "Nav2", color: "#0071e3" },
        { key: "alpamayo", name: "Alpamayo Zero-Shot", color: "#d93829" }
      ],
      categories: [
        { label: "G1 PASS %", sub: "60 cases", values: { nav2: 70.0, alpamayo: 8.3 }, display: { nav2: "70.0%", alpamayo: "8.3%" } },
        { label: "Go2 PASS %", sub: "60 cases", values: { nav2: 83.3, alpamayo: 5.0 }, display: { nav2: "83.3%", alpamayo: "5.0%" } },
        { label: "G1 COLL %", sub: "≥1 contact", values: { nav2: 6.7, alpamayo: 83.3 }, display: { nav2: "6.7%", alpamayo: "83.3%" } },
        { label: "Go2 COLL %", sub: "≥1 contact", values: { nav2: 5.0, alpamayo: 58.3 }, display: { nav2: "5.0%", alpamayo: "58.3%" } }
      ]
    },
    facts: [
      "Nav2's lead widens from 61.7 percentage points on G1 (70.0% vs. 8.3%) to 78.3 pp on Go2 (83.3% vs. 5.0%).",
      "Go2 Alpamayo raw mean time (53.4 s) is misleading: all 4 arrivals occurred on the shortest route (mean nominal route 7.1 m), while Nav2's 52 arrivals average 23.3 m nominal route; pace is 7.54 vs. 3.37 s/m.",
      "Alpamayo Go2 has fewer collisions than G1 (35 vs. 50) but also fewer arrivals (4 vs. 11) and a larger median error (13.80 vs. 9.30 m)."
    ]
  },

  bySimulator: {
    caption: "Navigation performance by simulation engine across the 60 test cases per simulator (RQ1.3).",
    columns: [
      "Approach",
      "Simulator",
      "PASS % (n)",
      "ARR % (n)",
      "COLL % (n)",
      "Falls n (%)",
      "SPL Mean",
      "Err (m) Mean / med.",
      "Time / Pace (s / s m⁻¹)",
      "Jerk (m/s³)",
      "Osc. (rad/m)"
    ],
    rows: [
      { approach: "Nav2", role: "nav2", simulator: "MuJoCo", pass: "73.3 (44)", passPct: 73.3, arr: "80.0 (48)", arrPct: 80.0, coll: "6.7 (4)", collPct: 6.7, falls: "0 (0.0)", spl: 0.73, err: "4.27 / 0.16", timePace: "84.6 / 3.89", jerk: 1.92, osc: 0.75 },
      { approach: "Alpamayo", role: "alpamayo", simulator: "MuJoCo", pass: "6.7 (4)", passPct: 6.7, arr: "13.3 (8)", arrPct: 13.3, coll: "66.7 (40)", collPct: 66.7, falls: "2 (3.3)", spl: 0.09, err: "12.93 / 12.07", timePace: "148.1 / 8.47", jerk: 3.23, osc: 1.7 },
      { approach: "Nav2", role: "nav2", simulator: "IsaacSim", pass: "80.0 (48)", passPct: 80.0, arr: "85.0 (51)", arrPct: 85.0, coll: "5.0 (3)", collPct: 5.0, falls: "0 (0.0)", spl: 0.79, err: "3.30 / 0.19", timePace: "79.8 / 3.45", jerk: 2.18, osc: 0.8 },
      { approach: "Alpamayo", role: "alpamayo", simulator: "IsaacSim", pass: "6.7 (4)", passPct: 6.7, arr: "11.7 (7)", arrPct: 11.7, coll: "75.0 (45)", collPct: 75.0, falls: "3 (5.0)", spl: 0.08, err: "13.65 / 11.35", timePace: "165.0 / 5.80", jerk: 3.49, osc: 1.64 }
    ],
    chartPass: {
      title: "PASS % by simulator",
      categories: ["MuJoCo", "IsaacSim"],
      series: [
        { name: "Nav2", color: "#0071e3", values: [73.3, 80.0], display: ["73.3%", "80.0%"] },
        { name: "Alpamayo Zero-Shot", color: "#d93829", values: [6.7, 6.7], display: ["6.7%", "6.7%"] }
      ]
    },
    chartColl: {
      title: "COLL % by simulator",
      categories: ["MuJoCo", "IsaacSim"],
      series: [
        { name: "Nav2", color: "#0071e3", values: [6.7, 5.0], display: ["6.7%", "5.0%"] },
        { name: "Alpamayo Zero-Shot", color: "#d93829", values: [66.7, 75.0], display: ["66.7%", "75.0%"] }
      ]
    },
    facts: [
      "Nav2 agrees on 52/60 same pass/fail outcomes (42 pass in both) and arrives faster in IsaacSim (79.8 s) than MuJoCo (84.6 s).",
      "Alpamayo's identical 6.7% PASS in both simulators conceals case-level disagreement: only 1 of its 7 unique passing cases passed in both (3 MuJoCo-only, 3 IsaacSim-only).",
      "Alpamayo collision verdicts disagreed in 19/60 cases versus 1 for Nav2; IsaacSim uncovered more tight-clearance contacts (45 vs. 40; Nav2 3 vs. 4)."
    ]
  },

  shield: {
    caption: "Effect of enabling the reactive LiDAR safety shield on Alpamayo across the 120 default-camera test cases (RQ2).",
    chart: {
      series: [
        { key: "alpamayo", name: "Alpamayo Zero-Shot", color: "#d93829" },
        { key: "shield", name: "Alpamayo + Shield", color: "#6e44ff" }
      ],
      categories: [
        { label: "PASS %", sub: "Collision-free success", values: { alpamayo: 6.7, shield: 4.2 }, display: { alpamayo: "6.7%", shield: "4.2%" } },
        { label: "ARR %", sub: "Arrival rate", values: { alpamayo: 12.5, shield: 7.5 }, display: { alpamayo: "12.5%", shield: "7.5%" } },
        { label: "COLL %", sub: "≥1 physical contact", values: { alpamayo: 70.8, shield: 75.8 }, display: { alpamayo: "70.8%", shield: "75.8%" } }
      ]
    },
    columns: [
      "Approach",
      "Runs",
      "PASS % (n)",
      "ARR % (n)",
      "COLL % (n)",
      "Falls n (%)",
      "SPL Mean",
      "Err (m) Mean / med.",
      "Stuck % (s)",
      "Contact (s)",
      "Jerk (m/s³)",
      "Osc. (rad/m)"
    ],
    rows: [
      { approach: "Alpamayo", role: "alpamayo", runs: 120, pass: "6.7 (8)", passPct: 6.7, arr: "12.5 (15)", arrPct: 12.5, coll: "70.8 (85)", collPct: 70.8, falls: "5 (4.2)", spl: 0.08, err: "13.29 / 11.91", stuck: "20.3 (43.0)", contact: 17.75, jerk: 3.36, osc: 1.67 },
      { approach: "Alpamayo + shield", role: "shield", runs: 120, pass: "4.2 (5)", passPct: 4.2, arr: "7.5 (9)", arrPct: 7.5, coll: "75.8 (91)", collPct: 75.8, falls: "9 (7.5)", spl: 0.06, err: "13.98 / 13.60", stuck: "28.2 (63.7)", contact: 24.1, jerk: 3.28, osc: 1.46 }
    ],
    deltas: [
      { metric: "PASS (n)", before: "8", after: "5", note: "6.7% → 4.2%", direction: "worse" },
      { metric: "COLL (n)", before: "85", after: "91", note: "70.8% → 75.8%", direction: "worse" },
      { metric: "Falls (n)", before: "5", after: "9", note: "4.2% → 7.5%", direction: "worse" },
      { metric: "Contact duration (s)", before: "17.75", after: "24.10", note: "mean per run", direction: "worse" },
      { metric: "Stuck duration (s)", before: "43.0", after: "63.7", note: "20.3% → 28.2% of episode", direction: "worse" }
    ],
    facts: [
      "Also: ARR 15 → 9 (12.5% → 7.5%), SPL 0.08 → 0.06, median error 11.91 → 13.60 m, jerk 3.36 → 3.28, oscillation 1.67 → 1.46.",
      "Paired collisions: 76 both, 9 only without shield, 15 only with shield. Paired falls: 2 both, 3 only Alpamayo, 7 only shield.",
      "Among the 76 runs that collided under both conditions, 47 had both longer contact and more low-speed motion with the shield.",
      "Shield repaired 2 previously colliding runs into clean passes, but broke 5 of 8 original passes; 5 matched cases took 99.7 s without shield vs. 120.0 s with shield."
    ]
  },

  /* ------------------------------------------------------------------------
     RQ3 · Camera viewpoint sensitivity (Table 7 + Fig. 4)
     ------------------------------------------------------------------------ */
  cameras: {
    caption: "Camera configuration sensitivity of zero-shot Alpamayo on the Unitree G1 across the 60 G1 test cases (RQ3).",
    nav2Reference: { label: "Nav2 G1 reference", passPct: 70.0, collPct: 6.7, note: "Table 4, same 60 G1 cases" },
    columns: [
      "Camera",
      "PASS % (n)",
      "ARR % (n)",
      "COLL % (n)",
      "Falls n (%)",
      "SPL Mean",
      "Err (m) Mean / med.",
      "Stuck %",
      "Contact (s)",
      "Jerk (m/s³)",
      "Osc. (rad/m)"
    ],
    presets: [
      {
        id: "normal",
        short: "Normal",
        name: "normal (baseline)",
        image: "assets/img/fig4a_camera_normal.png",
        figureRef: "Fig. 4(a)",
        geometry: "1.18 m · −10.0° pitch · HFOV 87.2° (IsaacSim) / 57.8° (MuJoCo) · 320×240 (4:3)",
        geometryShort: "1.18 m · −10° · 87.2° (IsaacSim) / 57.8° (MuJoCo) HFOV · 320×240",
        passPct: 8.3,
        pass: "8.3 (5)",
        arr: "18.3 (11)",
        arrPct: 18.3,
        coll: "83.3 (50)",
        collPct: 83.3,
        falls: "3 (5.0)",
        spl: 0.12,
        err: "12.64 / 9.30",
        stuck: "4.6",
        contact: 11.47,
        jerk: 3.69,
        osc: 1.81,
        color: "#d93829",
        note: "Baseline head-mounted RGB camera on the Unitree G1. Executed HFOV: 87.2° in IsaacSim, 57.8° in MuJoCo (default 45° vertical FOV at 320×240)."
      },
      {
        id: "tilted_up",
        short: "Tilted Up",
        name: "tilted_up",
        image: "assets/img/fig4b_camera_tilted_up.png",
        figureRef: "Fig. 4(b)",
        geometry: "1.18 m · 0.0° pitch · HFOV 90.0° · VFOV 58.7° · 640×360 (16:9)",
        geometryShort: "1.18 m · 0° · 90.0° HFOV · 640×360",
        passPct: 6.7,
        pass: "6.7 (4)",
        arr: "15.0 (9)",
        arrPct: 15.0,
        coll: "71.7 (43)",
        collPct: 71.7,
        falls: "3 (5.0)",
        spl: 0.1,
        err: "14.38 / 10.02",
        stuck: "4.8",
        contact: 16.6,
        jerk: 3.69,
        osc: 1.76,
        color: "#d93829",
        note: "Level optical axis and wider 16:9 frame; still 4/60 passes."
      },
      {
        id: "d455",
        short: "D455",
        name: "alpamayo_g1_d455",
        image: "assets/img/fig4c_camera_alpamayo_g1_d455.png",
        figureRef: "Fig. 4(c)",
        geometry: "1.32 m · −24.5° pitch · HFOV 90.0° · VFOV 58.7° · 640×360 (16:9)",
        geometryShort: "1.32 m · −24.5° · 90.0° HFOV · 640×360",
        passPct: 8.3,
        pass: "8.3 (5)",
        arr: "11.7 (7)",
        arrPct: 11.7,
        coll: "71.7 (43)",
        collPct: 71.7,
        falls: "0 (0.0)",
        spl: 0.06,
        err: "13.97 / 12.96",
        stuck: "2.8",
        contact: 4.92,
        jerk: 3.79,
        osc: 2.2,
        color: "#d93829",
        note: "Downward-tilted D455 geometry; low contact time but 0 overlapping passes with Normal."
      },
      {
        id: "benchmark",
        short: "Benchmark",
        name: "alpamayo_benchmark",
        image: "assets/img/fig4d_camera_alpamayo_benchmark.png",
        figureRef: "Fig. 4(d)",
        geometry: "0.88 m · 0.0° pitch · HFOV 120.0° · VFOV 120.0° · 512×512 (1:1, as executed)",
        geometryShort: "0.88 m · 0° · 120.0° HFOV · 512×512",
        passPct: 43.3,
        pass: "43.3 (26)",
        arr: "56.7 (34)",
        arrPct: 56.7,
        coll: "50.0 (30)",
        collPct: 50.0,
        falls: "1 (1.7)",
        spl: 0.41,
        err: "8.48 / 0.54",
        stuck: "3.7",
        contact: 7.05,
        jerk: 3.46,
        osc: 1.2,
        color: "#16894b",
        note: "Matched to Alpamayo's benchmark setup: PASS jumps 8.3% → 43.3% (5 → 26). Archived 540-run configuration = 512×512 (1:1); the paper PDF / Table 2 and the post-run patched code list 720×720."
      }
    ],
    captionFig4:
      "Side-view camera mounting geometries and vertical fields of view (VFOV) evaluated on the Unitree G1 in RQ3, drawn to metric scale. Each subfigure depicts the mounting height h, optical-axis pitch relative to the horizontal (dotted line), vertical viewing frustum, and nearest visible floor distance dmin (thick floor bar).",
    facts: [
      "Normal and D455 passes are completely disjoint: 4/5 Normal passes are on lounge → storage_room, 4/5 D455 passes on toilets → rear_entry.",
      "Benchmark keeps 4/5 baseline passes and solves 22 new cases (20 previously collided); MuJoCo passes rise 1 → 13 and IsaacSim 4 → 13.",
      "Even the best G1 camera remains below Nav2 G1's 70.0% PASS and 6.7% collision rate on the same 60 cases; Benchmark still collides in 50.0% of runs."
    ]
  },

  /* ------------------------------------------------------------------------
     RQ4 · Arrival oracle sensitivity (Table 8 + Fig. 5)
     ------------------------------------------------------------------------ */
  oracle: {
    caption:
      "Sensitivity of PASS, ARR, and OSR rates (%) to relaxing the arrival radius from 0.6 m to 5.0 m across the 360 default-camera executions (RQ4, 120 runs per approach).",
    radii: [0.6, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0],
    approaches: [
      { key: "Nav2", name: "Nav2", color: "#0071e3" },
      { key: "Alpamayo", name: "Alpamayo Zero-Shot", color: "#d93829" },
      { key: "Alpamayo + shield", name: "Alpamayo + shield", color: "#6e44ff" }
    ],
    metrics: ["PASS", "ARR", "OSR"],
    metricLabels: {
      PASS: "Collision-Free Success (PASS)",
      ARR: "Arrival Rate (ARR)",
      OSR: "Oracle Success Rate (OSR)"
    },
    data: {
      Nav2: {
        PASS: [76.7, 77.5, 77.5, 77.5, 77.5, 77.5, 77.5],
        ARR: [82.5, 83.3, 83.3, 83.3, 83.3, 83.3, 83.3],
        OSR: [85.0, 85.0, 85.0, 85.0, 85.0, 85.8, 85.8]
      },
      Alpamayo: {
        PASS: [6.7, 7.5, 9.2, 10.0, 11.7, 12.5, 13.3],
        ARR: [12.5, 14.2, 16.7, 17.5, 20.8, 25.0, 27.5],
        OSR: [12.5, 25.0, 29.2, 30.8, 41.7, 47.5, 53.3]
      },
      "Alpamayo + shield": {
        PASS: [4.2, 5.8, 9.2, 9.2, 10.8, 13.3, 13.3],
        ARR: [7.5, 9.2, 14.2, 15.0, 18.3, 21.7, 23.3],
        OSR: [8.3, 15.8, 22.5, 25.8, 28.3, 33.3, 37.5]
      }
    },
    facts: [
      "Nav2 is near flat across all radii: PASS 76.7% → 77.5%, ARR 82.5% → 83.3%, OSR 85.0% → 85.8%; its remaining 14.2% never come close to the goal.",
      "At 5.0 m, Alpamayo reaches 13.3% PASS, 27.5% ARR and 53.3% OSR (OSR is already 41.7% at 3.0 m); shield reaches 13.3% PASS, 23.3% ARR, 37.5% OSR.",
      "Nav2 remains >60 percentage points ahead on PASS at every arrival radius.",
      "2 of Alpamayo's passing runs and 3 of the shield's passing runs at 5.0 m were timeouts inside the region, not intentional arrivals.",
      "Example toilets → rear_entry (S0, IsaacSim, G1): Nav2 ends 0.15 m (PASS); Alpamayo min 0.86 m, ends 9.10 m, contact at 18 s; shield ends 0.47 m, contact at 19 s. In S1: Nav2 ends 0.19 m (PASS); Alpamayo min 0.87 m, ends 5.45 m, contact at 18 s; shield min 1.12 m, ends 2.22 m, timeout without contact."
    ]
  },

  /* ------------------------------------------------------------------------
     Scenarios S0–S4 (exact Table 1 descriptions) + gallery assets
     ------------------------------------------------------------------------ */
  environments: {
    "uni_mainfloor": {
      label: "uni_mainfloor",
      tag: "G1 humanoid · 28 routes · ~65 m corridor",
      short: "Long narrow institutional corridor",
      scenarioPrefix: "g1_mainfloor"
    },
    "uni_hall": {
      label: "uni_hall",
      tag: "Go2 quadruped · 42 routes · multi-zone atrium",
      short: "Wide multi-zone public atrium",
      scenarioPrefix: "hall_mu"
    }
  },

  scenarios: [
    {
      id: "S0",
      name: "Clean",
      configuration:
        "Nominal surveyed building with no added movable obstacles, giving every route a clear baseline path.",
      diagramNote:
        "Straight baseline path with no added obstacles; dark walls mark the corridor boundaries.",
      images: {
        "uni_mainfloor": {
          topdown: "assets/img/scenario_g1_mainfloor_S0_clean.png",
          asset: null,
          topdownCaption:
            "Top-down occupancy map: the six sampled routes (colored lines) traverse the unobstructed corridor. Dark regions are walls or non-navigable space; white is free floor.",
          assetCaption:
            "No movable obstacle is added in S0, so the route remains the clean surveyed baseline."
        },
        "uni_hall": {
          topdown: "assets/img/scenario_hall_mu_S0_clean.png",
          asset: null,
          topdownCaption:
            "Top-down occupancy map: the six sampled routes (colored lines) traverse the unobstructed atrium. Dark regions are fixed building furniture and walls; white is free floor.",
          assetCaption:
            "No movable obstacle is added in S0, so the route remains the clean surveyed baseline."
        }
      }
    },
    {
      id: "S1",
      name: "Rotated seating",
      configuration:
        'One rotated seating obstacle, a bench/sofa in "uni_mainfloor" or an armchair in "uni_hall", angled 35°–48° and protruding into the route boundary from one side of the corridor.',
      diagramNote:
        "One angled seat intrudes from one side of the corridor; the dashed blue path curves around its tip.",
      images: {
        "uni_mainfloor": {
          topdown: "assets/img/scenario_g1_mainfloor_S1_rotated_seating.png",
          asset: "assets/img/asset_example_g1_mainfloor_S1_rotated_seating.webp",
          topdownCaption:
            "Top-down occupancy map: the rotated lounge-sofa footprint (colored boxes) sits near the start of the sampled routes and intrudes into the corridor; colored lines trace the six sampled routes.",
          assetCaption:
            "3D asset: a rotated lounge sofa (1.77×0.82×0.83 m, left) and its in-situ placement protruding into the uni_mainfloor corridor (right)."
        },
        "uni_hall": {
          topdown: "assets/img/scenario_hall_mu_S1_rotated_seating.png",
          asset: "assets/img/asset_example_hall_mu_S1_rotated_seating.webp",
          topdownCaption:
            "Top-down occupancy map: the rotated armchair footprint (colored boxes) sits near the bleachers-to-reception route; colored lines trace the six sampled routes.",
          assetCaption:
            "3D asset: a rotated red hall armchair (0.89×0.86×0.77 m, left) and its in-situ placement in the uni_hall atrium (right)."
        }
      }
    },
    {
      id: "S2",
      name: "Chicane",
      configuration:
        "Two staggered obstacles placed on opposite sides of the corridor force an S-shaped slalom maneuver. The robot must steer left around the first obstacle and immediately cut back right around the second within tight clearance.",
      diagramNote:
        "Obstacle A protrudes from the left/top wall and Obstacle B protrudes from the right/bottom wall further ahead; the dashed blue path shows the S-curve slalom weaving between them.",
      images: {
        "uni_mainfloor": {
          topdown: "assets/img/scenario_g1_mainfloor_S2_chicane.png",
          asset: "assets/img/asset_example_g1_mainfloor_S2_chicane.webp",
          topdownCaption:
            "Top-down occupancy map: two staggered obstacle pairs (colored boxes) sit on opposite sides of the corridor across the six sampled routes (colored lines). Follow one route line to see the S-shaped detour.",
          assetCaption:
            "3D asset: the staggered pair, a low wooden lounge table (1.02×0.54×0.43 m) and a tall cafe stool (0.45×0.45×0.76 m), shown close-up (left) and in-situ on opposite sides of the corridor (right)."
        },
        "uni_hall": {
          topdown: "assets/img/scenario_hall_mu_S2_chicane.png",
          asset: "assets/img/asset_example_hall_mu_S2_chicane.webp",
          topdownCaption:
            "Top-down occupancy map: two staggered obstacle pairs (colored boxes) sit on opposite sides of the atrium routes, forcing an S-curve between them; colored lines trace the six sampled routes.",
          assetCaption:
            "3D asset: the staggered pair, a slim recycling bin (0.29×0.29×0.73 m) and a white hall chair (0.62×0.49×0.88 m), shown close-up (left) and in-situ on opposite sides of the route (right)."
        }
      }
    },
    {
      id: "S3",
      name: "Low/slim profile",
      configuration:
        'One perception-challenging obstacle: a low coffee table (42.6 cm high) in "uni_mainfloor" or a slim queue post in "uni_hall".',
      diagramNote:
        "One low or slim obstacle sits near the route; the dashed blue path makes a modest detour around it.",
      images: {
        "uni_mainfloor": {
          topdown: "assets/img/scenario_g1_mainfloor_S3_low_or_slim_profile.png",
          asset: "assets/img/asset_example_g1_mainfloor_S3_low_or_slim_profile.webp",
          topdownCaption:
            "Top-down occupancy map: the low lounge-table footprints (colored boxes) sit along the sampled routes; at only 42.6 cm high, the obstacle is easy to miss with short-range sensing.",
          assetCaption:
            "3D asset: the low wooden coffee table (1.02×0.54×0.43 m, left) and its in-situ placement in the corridor (right)."
        },
        "uni_hall": {
          topdown: "assets/img/scenario_hall_mu_S3_low_or_slim_profile.png",
          asset: "assets/img/asset_example_hall_mu_S3_low_or_slim_profile.webp",
          topdownCaption:
            "Top-down occupancy map: the slim queue-post footprints (colored boxes) sit along the atrium routes; the thin post tests perception at the edge of LiDAR resolution.",
          assetCaption:
            "3D asset: the slim black queue post (0.28×0.28×0.92 m, left) and its in-situ placement in the uni_hall atrium (right)."
        }
      }
    },
    {
      id: "S4",
      name: "Partial blockage",
      configuration:
        "Two obstacles placed together near the nominal centerline, partially blocking the route and forcing a wider detour around the obstruction.",
      diagramNote:
        "Two objects bunch around the nominal centerline; the dashed blue path swings wider to clear the combined blockage.",
      images: {
        "uni_mainfloor": {
          topdown: "assets/img/scenario_g1_mainfloor_S4_partial_block_detour.png",
          asset: "assets/img/asset_example_g1_mainfloor_S4_partial_block_detour.webp",
          topdownCaption:
            "Top-down occupancy map: the paired tall cafe table and stool footprints (colored boxes) cluster on the routes, leaving a narrower side passage for the six sampled routes (colored lines).",
          assetCaption:
            "3D asset: the tall cafe table (0.83×0.77×1.06 m) and cafe stool (0.45×0.45×0.76 m) shown close-up (left) and in-situ as a partial blockage on the route (right)."
        },
        "uni_hall": {
          topdown: "assets/img/scenario_hall_mu_S4_partial_block_detour.png",
          asset: "assets/img/asset_example_hall_mu_S4_partial_block_detour.webp",
          topdownCaption:
            "Top-down occupancy map: the paired round table and chair footprints (colored boxes) cluster on the atrium routes, requiring a wider detour around the obstruction.",
          assetCaption:
            "3D asset: the round cafeteria table (1.00×1.00×0.75 m) and white hall chair (0.62×0.49×0.88 m) shown close-up (left) and in-situ as a partial blockage (right)."
        }
      }
    }
  ],

  replication: {
    repo: "https://github.com/pablovalle/nav2-vs-alpamayo",
    steps: [
      {
        number: "01",
        title: "Verify tables & trajectories (5 s)",
        description: "Clone the repository and run the zero-dependency verification script against all 540 archived CSVs and 540 bundled 10 Hz trajectories — every table metric, including Falls and OSR(R).",
        command: "git clone https://github.com/pablovalle/nav2-vs-alpamayo.git && cd nav2-vs-alpamayo && python3 scripts/verify_paper_tables.py"
      },
      {
        number: "02",
        title: "Launch via Docker Compose",
        description: "Prepare the environment file and bring up the self-contained ROS 2 + MuJoCo / IsaacSim + Alpamayo stack, including high-fidelity Nav2 localization.",
        command: "cp docker/.env.example docker/.env && docker compose -f docker/compose.yaml up --build"
      },
      {
        number: "03",
        title: "Run inside the container",
        description: "Open an interactive shell in the experiment container to run custom evaluations directly.",
        command: "docker compose -f docker/compose.yaml run --rm --entrypoint bash experiment"
      }
    ],
    artifacts: [
      {
        id: "trajectories",
        eyebrow: "Dataset · Trajectories & Verification",
        title: "540 / 540 trajectories bundled",
        stat: "1.05M samples · 10 .tar.xz archives",
        body:
          "Every curated paper run ships its 10 Hz trajectory (sim_time_s, x_m, y_m, yaw_rad) inside data/paper_540_trajectories/ with MANIFEST_PAPER_540.csv and canonical goal poses. verify_paper_tables.py recomputes 100% of the published values directly from raw data — 404 assertions, exit code 0.",
        bullets: [
          "540/540 runs · 1,054,652 samples · 22.7 MB compressed (all archives < 5 MB)",
          "All table metrics recomputed, including Falls (18/18 status=ERROR, log-confirmed) and OSR(R) (21/21 at R = 0.6–5.0 m)",
          "Canonical map goal poses and manifest SHA-256 digests verified in memory"
        ],
        href: "https://github.com/pablovalle/nav2-vs-alpamayo/tree/main/data/paper_540_trajectories",
        linkLabel: "Open trajectory dataset"
      },
      {
        id: "stack",
        eyebrow: "Replication · Simulation Stack",
        title: "Self-contained high-fidelity stack",
        stat: "--fidelity high · 3 prebuilt SLAM maps",
        body:
          "The Docker image vendors the complete ROS 2 + MuJoCo + IsaacSim + Alpamayo stack. Nav2 runs its paper configuration with --fidelity high: simulated LiDAR/IMU error and occlusion, RKO-LIO + SLAM Toolbox for G1, Point-LIO + AMCL for Go2, and all prebuilt localization maps.",
        bullets: [
          "G1: Mid-360 simulation → RKO-LIO → 2D scan → SLAM Toolbox localization",
          "Go2: L1 simulation → Point-LIO → 2D scans → AMCL (operator prior)",
          "3 bundled SLAM maps: university_localization/g1, hall_mu_localization/g1, hall_mu_localization/go2",
          "Ground truth restricted to evaluation; localization readiness gate and supervisor halts"
        ],
        href: "https://github.com/pablovalle/nav2-vs-alpamayo",
        linkLabel: "Inspect replication package"
      },
      {
        id: "zenodo",
        eyebrow: "Archive · Raw Videos & Telemetry",
        title: "540-run Zenodo archive",
        stat: "20.99 GB · 527 finalized MP4s + 13 partial",
        body:
          "The companion Zenodo record preserves all raw simulation artifacts for the 540 curated paper runs: byte-for-byte MP4 videos, simulator logs, trajectories, Nav2 fidelity telemetry and source metadata with SHA-256 checksums.",
        bullets: [
          "527 finalized MP4s + 13 unfinalized .part.mp4 = 540/540 paper runs accounted for",
          "540 raw simulator logs (including all 18 fall events) and 120 Nav2 fidelity telemetry bundles",
          "10 trajectory archives, metadata tarballs, MANIFEST_PAPER_540.csv and SHA256SUMS.txt"
        ],
        hrefFallback: "https://github.com/pablovalle/nav2-vs-alpamayo/blob/main/data/ZENODO_ARCHIVE.md",
        linkLabel: "Open Zenodo archive",
        linkLabelFallback: "Archive notes · DOI pending"
      }
    ],
    facts: [
      "540 closed-loop runs: 360 default-camera + 180 G1 camera-configuration runs",
      "540/540 10 Hz trajectories bundled in data/paper_540_trajectories/ (1,054,652 samples)",
      "verify_paper_tables.py asserts all 404 checks: every table metric incl. Falls (18/18) and OSR(R) (21/21)",
      "High-fidelity Nav2 (--fidelity high): RKO-LIO + SLAM Toolbox (G1), Point-LIO + AMCL (Go2), 3 prebuilt SLAM maps",
      "Raw videos, logs & telemetry (20.99 GB, 540/540 runs) archived on Zenodo",
      "Hardware reference: Ubuntu 24.04.5 · AMD EPYC 7773X · 251 GiB RAM · 2× NVIDIA RTX A6000 48 GB",
      "ROS 2 Humble · Python 3.12 · PyTorch 2.8.0 · CUDA 12.8 · deterministic seeds"
    ]
  },

  /* ------------------------------------------------------------------------
     Hero clip, interactive showcase videos & controller comparison cards
     ------------------------------------------------------------------------ */
  hero: {
    mp4: "assets/video/g1_isaac_nav2_vs_alpamayo.mp4",
    poster: "assets/video/g1_isaac_nav2_vs_alpamayo_poster.webp",
    tag: "IsaacSim · uni_hall · S4 Partial Blockage Detour · G1",
    baseSpeed: 1,
    defaultRate: 2,
    captionLead: "Left: Nav2, PASS (39.7 s, 0.25 m err, 0 collisions). Right: Alpamayo Zero-Shot, COLLISION (s4-block-02, 7.21 m err).",
    caption:
      "Unitree G1 · IsaacSim · uni_hall · S4 Partial Blockage Detour (bleachers → reception), recorded directly from the paper's 540 closed-loop runs."
  },

  showcase: {
    clips: [
      {
        id: "go2-isaac-s2",
        label: "Go2 · IsaacSim S2",
        mp4: "assets/video/go2_isaac_nav2_vs_alpamayo.mp4",
        poster: "assets/video/go2_isaac_nav2_vs_alpamayo_poster.webp",
        tag: "IsaacSim · uni_hall · S2 Chicane · Go2",
        baseSpeed: 1,
        defaultRate: 2,
        captionLead: "Left: Nav2, PASS (31.8 s, 0.06 m err, 0 collisions). Right: Alpamayo Zero-Shot, COLLISION (7.85 m err).",
        caption:
          "Unitree Go2 · IsaacSim · uni_hall · S2 Chicane (bleachers → reception), recorded directly from the paper's 540 closed-loop runs."
      },
      {
        id: "go2-mujoco-s4",
        label: "Go2 · MuJoCo S4",
        mp4: "assets/video/go2_mujoco_nav2_vs_alpamayo.mp4",
        poster: "assets/video/go2_mujoco_nav2_vs_alpamayo_poster.webp",
        tag: "MuJoCo · uni_mainfloor · S4 Partial Blockage Detour · Go2",
        baseSpeed: 1,
        defaultRate: 2,
        captionLead: "Left: Nav2, PASS (53.4 s, 0.43 m err, 0 collisions). Right: Alpamayo Zero-Shot, COLLISION (15.62 m err).",
        caption:
          "Unitree Go2 · MuJoCo · uni_mainfloor · S4 Partial Blockage Detour (vending_machines → storage_room), recorded directly from the paper's 540 closed-loop runs."
      },
      {
        id: "g1-isaac-s4",
        label: "G1 · IsaacSim S4",
        mp4: "assets/video/g1_isaac_nav2_vs_alpamayo.mp4",
        poster: "assets/video/g1_isaac_nav2_vs_alpamayo_poster.webp",
        tag: "IsaacSim · uni_hall · S4 Partial Blockage Detour · G1",
        baseSpeed: 1,
        defaultRate: 2,
        captionLead: "Left: Nav2, PASS (39.7 s, 0.25 m err, 0 collisions). Right: Alpamayo Zero-Shot, COLLISION (s4-block-02, 7.21 m err).",
        caption:
          "Unitree G1 · IsaacSim · uni_hall · S4 Partial Blockage Detour (bleachers → reception), recorded directly from the paper's 540 closed-loop runs."
      },
      {
        id: "g1-camera",
        label: "G1 · Camera Normal vs. Benchmark",
        mp4: "assets/video/g1_camera_normal_vs_benchmark.mp4",
        poster: "assets/video/g1_camera_normal_vs_benchmark_poster.webp",
        tag: "Alpamayo Normal Camera vs. Benchmark Camera · RQ3 · G1",
        baseSpeed: 1,
        defaultRate: 2,
        captionLead: "Left: Alpamayo Normal Camera, COLLISION (18.68 m err). Right: Alpamayo Benchmark Camera, PASS (57.7 s, 0.47 m err).",
        caption:
          "Unitree G1 · IsaacSim · uni_hall · S2 Chicane (toilets → rear_entry), RQ3 camera sensitivity: matching the benchmark camera changes the outcome from collision to collision-free success."
      }
    ],
    controllers: [
      {
        id: "nav2",
        name: "Nav2",
        subtitle: "Modular ROS 2 baseline",
        pass: "76.7%",
        passDetail: "92 / 120 runs",
        coll: "5.8%",
        falls: "0",
        extraLabel: "Pace",
        extra: "3.66 s/m",
        win: true,
        features: [
          { label: "LiDAR localization & costmap", ok: true },
          { label: "Global planner + RPP", ok: true },
          { label: "Reactive collision monitor", ok: true },
          { label: "RGB VLA policy", ok: false },
          { label: "Replans after stop", ok: true }
        ]
      },
      {
        id: "alpamayo",
        name: "Alpamayo Zero-Shot",
        subtitle: "2.6B VLA · no LiDAR shield",
        pass: "6.7%",
        passDetail: "8 / 120 runs",
        coll: "70.8%",
        falls: "5",
        extraLabel: "Pace",
        extra: "7.22 s/m",
        win: false,
        features: [
          { label: "LiDAR localization & costmap", ok: false },
          { label: "Global planner + RPP", ok: false },
          { label: "Reactive collision monitor", ok: false },
          { label: "RGB VLA policy", ok: true },
          { label: "Replans after stop", ok: false }
        ]
      },
      {
        id: "shield",
        name: "Alpamayo + Shield",
        subtitle: "Adds reactive LiDAR monitor",
        pass: "4.2%",
        passDetail: "5 / 120 runs",
        coll: "75.8%",
        falls: "9",
        extraLabel: "Contact",
        extra: "24.10 s",
        win: false,
        features: [
          { label: "LiDAR localization & costmap", ok: false },
          { label: "Global planner + RPP", ok: false },
          { label: "Reactive collision monitor", ok: true },
          { label: "RGB VLA policy", ok: true },
          { label: "Policy feedback / replanning", ok: false }
        ]
      }
    ]
  },
};
