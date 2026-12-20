from datetime import datetime
from pathlib import Path
import time
import numpy as np
import pandas as pd
import streamlit as st

# ---------------------------------------------------------------------------
# Color Palette & Page Configuration (3 Contrasting Colors)
# 1. Navy (#0F172A)     -> Primary text, dark sidebar, headings
# 2. Sky Blue (#0284C7) -> Active telemetry, route waypoints, healthy status
# 3. Amber (#D97706)    -> Boat marker, warnings, alerts, action accents
# ---------------------------------------------------------------------------
NAVY = "#0F172A"
SKY_BLUE = "#0284C7"
AMBER = "#D97706"

st.set_page_config(
    page_title="ASV Ground Station — Floating Waste & Telemetry",
    layout="wide",
    initial_sidebar_state="expanded",
)

st.markdown(
    f"""
    <style>
        /* Light main canvas & dark readable typography */
        .stApp {{
            background-color: #F8FAFC;
            color: {NAVY};
        }}
        h1, h2, h3, p, label, span {{
            color: {NAVY};
        }}

        /* Dark sidebar for clear contrast */
        section[data-testid="stSidebar"] {{
            background-color: {NAVY};
            color: #F8FAFC;
        }}
        section[data-testid="stSidebar"] h1,
        section[data-testid="stSidebar"] h2,
        section[data-testid="stSidebar"] h3,
        section[data-testid="stSidebar"] label,
        section[data-testid="stSidebar"] p,
        section[data-testid="stSidebar"] span,
        section[data-testid="stSidebar"] .stMarkdown {{
            color: #F8FAFC !important;
        }}
        section[data-testid="stSidebar"] input {{
            color: {NAVY} !important;
            background-color: #FFFFFF !important;
        }}

        /* Ensure metric labels and values stay dark and crisp on light cards */
        div[data-testid="stMetricLabel"] label,
        div[data-testid="stMetricValue"] div,
        div[data-testid="stMetricDelta"] div {{
            color: {NAVY} !important;
        }}

        /* Accent progress bars in Sky Blue */
        div[data-testid="stProgress"] > div > div > div {{
            background-color: {SKY_BLUE};
        }}

        /* Highlight primary/emergency buttons */
        button[kind="primary"] {{
            background-color: #DC2626 !important;
            border-color: #DC2626 !important;
            color: #FFFFFF !important;
        }}
    </style>
    """,
    unsafe_allow_html=True,
)

# ---------------------------------------------------------------------------
# Project Constants & 5 Waypoints Near (12.5221, 76.8955)
# ---------------------------------------------------------------------------
BASE_DIR = Path(__file__).resolve().parent
LOGS_DIR = BASE_DIR / "logs"
LOGS_DIR.mkdir(exist_ok=True)

MAX_HISTORY_ROWS = 100
WASTE_TYPES = ["None", "None", "Plastic Bottle", "Wrapper", "Foam"]

WAYPOINTS_DF = pd.DataFrame(
    {
        "ID": ["WP-01", "WP-02", "WP-03", "WP-04", "WP-05"],
        "Label": [
            "Launch & Dock",
            "North Debris Zone",
            "Center Survey Buoy",
            "East Inlet Channel",
            "Return Berth",
        ],
        "Latitude": [12.5221, 12.5226, 12.5230, 12.5224, 12.5219],
        "Longitude": [76.8955, 76.8959, 76.8965, 76.8962, 76.8953],
    }
)


def haversine_meters(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Compute great-circle distance in meters between two GPS coordinates."""
    r_earth = 6_371_000.0
    phi1, phi2 = np.radians(lat1), np.radians(lat2)
    d_phi = np.radians(lat2 - lat1)
    d_lambda = np.radians(lon2 - lon1)
    a = np.sin(d_phi / 2.0) ** 2 + np.cos(phi1) * np.cos(phi2) * np.sin(d_lambda / 2.0) ** 2
    return float(2.0 * r_earth * np.arcsin(np.sqrt(a)))


def append_operation(op_type: str, detail: str, waypoint_id: str) -> None:
    """Append an operational event to session history (capped at 100 rows)."""
    entry = pd.DataFrame(
        {
            "Timestamp": [datetime.now().strftime("%H:%M:%S")],
            "Event": [op_type],
            "Details": [detail],
            "Waypoint": [waypoint_id],
        }
    )
    st.session_state.operations_history = pd.concat(
        [st.session_state.operations_history, entry], ignore_index=True
    ).tail(MAX_HISTORY_ROWS)


def init_session_state() -> None:
    """Initialize all session state buffers and project metadata."""
    now_str = datetime.now().strftime("%H:%M:%S")
    start_lat = float(WAYPOINTS_DF.loc[0, "Latitude"])
    start_lon = float(WAYPOINTS_DF.loc[0, "Longitude"])
    target_lat = float(WAYPOINTS_DF.loc[1, "Latitude"])
    target_lon = float(WAYPOINTS_DF.loc[1, "Longitude"])
    init_dist = round(haversine_meters(start_lat, start_lon, target_lat, target_lon), 1)

    if "telemetry_history" not in st.session_state:
        st.session_state.telemetry_history = pd.DataFrame(
            {
                "Timestamp": [now_str],
                "Latitude": [start_lat],
                "Longitude": [start_lon],
                "Speed_mps": [0.85],
                "Waypoint_ID": ["WP-02"],
                "Distance_m": [init_dist],
                "Step_Dist_m": [0.0],
                "Boat_Status": ["En Route"],
                "Battery_Pct": [92.0],
                "Battery_V": [12.52],
                "Bin_Pct": [15],
                "Waste_Item": ["None"],
            }
        )

    if "operations_history" not in st.session_state:
        st.session_state.operations_history = pd.DataFrame(
            {
                "Timestamp": [now_str],
                "Event": ["System Startup"],
                "Details": ["Ground station initialized in Autonomous mode"],
                "Waypoint": ["WP-02"],
            }
        )

    if "completed_runs" not in st.session_state:
        st.session_state.completed_runs = pd.DataFrame(
            columns=[
                "Run_ID",
                "Logged_At",
                "Mode",
                "Waypoints_Visited",
                "Distance_m",
                "Waste_Collected",
                "Battery_Used_Pct",
                "Final_Bin_Pct",
            ]
        )

    if "nav_mode" not in st.session_state:
        st.session_state.nav_mode = "Autonomous"
    if "conveyor_on" not in st.session_state:
        st.session_state.conveyor_on = True
    if "initial_battery_pct" not in st.session_state:
        st.session_state.initial_battery_pct = 92.0
    if "total_waste_collected" not in st.session_state:
        st.session_state.total_waste_collected = 0
    if "alert_count" not in st.session_state:
        st.session_state.alert_count = 0


def simulate_step() -> None:
    """
    Generate one telemetry tick.
    Swap this function for a Serial / MQTT / HTTP reader connected to your
    ESP32, Arduino, or Raspberry Pi without changing the UI pages below.
    """
    prev = st.session_state.telemetry_history.iloc[-1]
    mode = st.session_state.nav_mode
    conveyor = st.session_state.conveyor_on

    wp_ids = WAYPOINTS_DF["ID"].tolist()
    curr_wp_id = str(prev["Waypoint_ID"]) if str(prev["Waypoint_ID"]) in wp_ids else "WP-02"
    curr_wp_idx = wp_ids.index(curr_wp_id)

    # Determine target waypoint based on navigation mode
    if mode == "Return Home":
        target_idx = 0  # WP-01
    else:
        target_idx = curr_wp_idx

    target_row = WAYPOINTS_DF.iloc[target_idx]
    target_lat = float(target_row["Latitude"])
    target_lon = float(target_row["Longitude"])
    target_id = str(target_row["ID"])

    curr_lat = float(prev["Latitude"])
    curr_lon = float(prev["Longitude"])
    dist_before = haversine_meters(curr_lat, curr_lon, target_lat, target_lon)

    # Move boat according to mode
    if mode == "Emergency Stop":
        speed = 0.0
        new_lat, new_lon = curr_lat, curr_lon
        boat_status = "Emergency Stopped"
    elif mode == "Stop":
        speed = 0.0
        new_lat, new_lon = curr_lat, curr_lon
        boat_status = "Stopped"
    elif mode == "Hold Position":
        speed = round(float(np.random.uniform(0.0, 0.08)), 2)
        new_lat = round(curr_lat + float(np.random.normal(0.0, 0.000012)), 6)
        new_lon = round(curr_lon + float(np.random.normal(0.0, 0.000012)), 6)
        boat_status = "Holding Position"
    else:
        speed = round(float(np.random.uniform(0.65, 1.15)), 2)
        if dist_before > 1.0:
            step_meters = min(dist_before, speed * 2.5 + float(np.random.uniform(1.0, 2.5)))
            fraction = step_meters / dist_before
            new_lat = round(
                curr_lat + (target_lat - curr_lat) * fraction + float(np.random.normal(0.0, 0.00001)),
                6,
            )
            new_lon = round(
                curr_lon + (target_lon - curr_lon) * fraction + float(np.random.normal(0.0, 0.00001)),
                6,
            )
        else:
            new_lat, new_lon = target_lat, target_lon
        boat_status = "Returning Home" if mode == "Return Home" else "En Route (Autonomous)"

    step_dist = round(haversine_meters(curr_lat, curr_lon, new_lat, new_lon), 2)
    dist_after = round(haversine_meters(new_lat, new_lon, target_lat, target_lon), 1)

    # Switch waypoint automatically when within <= 8 m in Autonomous mode
    next_wp_id = target_id
    if mode == "Autonomous" and dist_after <= 8.0:
        reached_id = target_id
        next_wp_idx = (curr_wp_idx + 1) % len(wp_ids)
        next_wp_id = wp_ids[next_wp_idx]
        next_wp_row = WAYPOINTS_DF.iloc[next_wp_idx]
        dist_after = round(
            haversine_meters(
                new_lat,
                new_lon,
                float(next_wp_row["Latitude"]),
                float(next_wp_row["Longitude"]),
            ),
            1,
        )
        append_operation(
            "Waypoint Reached",
            f"Reached {reached_id} (<=8 m); next target {next_wp_id}",
            next_wp_id,
        )

    # Slow battery drain proportional to motor/conveyor activity
    drain = 0.05 if mode in ("Stop", "Emergency Stop") else (0.35 if conveyor else 0.22)
    new_bat_pct = round(max(5.0, float(prev["Battery_Pct"]) - drain), 1)
    new_bat_v = round(10.6 + (new_bat_pct / 100.0) * 2.0, 2)

    # Waste detection & bin fill (+5% per waste item when conveyor is ON)
    waste_item = "None" if mode in ("Stop", "Emergency Stop") else str(np.random.choice(WASTE_TYPES))
    new_bin_pct = int(prev["Bin_Pct"])
    if waste_item != "None" and conveyor and new_bin_pct < 100:
        new_bin_pct = min(100, new_bin_pct + 5)
        st.session_state.total_waste_collected += 1
        append_operation("Waste Pickup", f"Collected {waste_item}; bin at {new_bin_pct}%", next_wp_id)

    if new_bat_pct <= 25.0 and float(prev["Battery_Pct"]) > 25.0:
        st.session_state.alert_count += 1
        append_operation("Low Battery", f"Battery dropped to {new_bat_pct:.1f}% ({new_bat_v:.2f} V)", next_wp_id)
    if new_bin_pct >= 85 and int(prev["Bin_Pct"]) < 85:
        st.session_state.alert_count += 1
        append_operation("Bin Full Warning", f"Waste bin reached {new_bin_pct}% capacity", next_wp_id)

    new_row = pd.DataFrame(
        {
            "Timestamp": [datetime.now().strftime("%H:%M:%S")],
            "Latitude": [new_lat],
            "Longitude": [new_lon],
            "Speed_mps": [speed],
            "Waypoint_ID": [next_wp_id],
            "Distance_m": [dist_after],
            "Step_Dist_m": [step_dist],
            "Boat_Status": [boat_status],
            "Battery_Pct": [new_bat_pct],
            "Battery_V": [new_bat_v],
            "Bin_Pct": [new_bin_pct],
            "Waste_Item": [waste_item],
        }
    )

    st.session_state.telemetry_history = pd.concat(
        [st.session_state.telemetry_history, new_row], ignore_index=True
    ).tail(MAX_HISTORY_ROWS)


def log_completed_work() -> None:
    """Summarize the current mission telemetry into Completed Work Runs and save to logs/."""
    df = st.session_state.telemetry_history
    if df.empty:
        return

    total_dist = round(float(df["Step_Dist_m"].sum()), 1)
    waste_count = int((df["Waste_Item"] != "None").sum())
    visited_wps = ", ".join(pd.unique(df["Waypoint_ID"]).tolist())
    last_row = df.iloc[-1]
    bat_used = round(
        max(0.0, float(st.session_state.initial_battery_pct) - float(last_row["Battery_Pct"])),
        1,
    )

    run_id = f"RUN-{len(st.session_state.completed_runs) + 1:03d}"
    summary_row = pd.DataFrame(
        {
            "Run_ID": [run_id],
            "Logged_At": [datetime.now().strftime("%Y-%m-%d %H:%M:%S")],
            "Mode": [st.session_state.nav_mode],
            "Waypoints_Visited": [visited_wps],
            "Distance_m": [total_dist],
            "Waste_Collected": [waste_count],
            "Battery_Used_Pct": [bat_used],
            "Final_Bin_Pct": [int(last_row["Bin_Pct"])],
        }
    )

    st.session_state.completed_runs = pd.concat(
        [st.session_state.completed_runs, summary_row], ignore_index=True
    ).tail(MAX_HISTORY_ROWS)

    # Persist CSV files in logs/
    st.session_state.completed_runs.to_csv(LOGS_DIR / "completed_runs.csv", index=False)
    st.session_state.telemetry_history.to_csv(LOGS_DIR / "telemetry_history.csv", index=False)
    st.session_state.operations_history.to_csv(LOGS_DIR / "operations_history.csv", index=False)

    append_operation(
        "Completed Work Logged",
        f"Saved {run_id} ({total_dist} m, {waste_count} waste items)",
        str(last_row["Waypoint_ID"]),
    )


# ---------------------------------------------------------------------------
# Initialize State & Sidebar Controls
# ---------------------------------------------------------------------------
init_session_state()

PAGES = [
    "1. GPS Waypoints",
    "2. Telemetry Logging",
    "3. Battery, Bin & Vehicle",
]

with st.sidebar:
    st.title("ASV Ground Station")
    selected_page = st.radio("Navigation Sections", PAGES, index=0)

    st.divider()
    st.subheader("Live & Mission Controls")
    live_sim = st.toggle("Simulate Live Telemetry", value=False)
    update_sec = st.slider("Update Interval (s)", min_value=1, max_value=10, value=2)

    modes = ["Autonomous", "Hold Position", "Return Home", "Stop"]
    current_mode_idx = modes.index(st.session_state.nav_mode) if st.session_state.nav_mode in modes else 0
    new_mode = st.radio("Navigation Mode", modes, index=current_mode_idx)
    if new_mode != st.session_state.nav_mode:
        st.session_state.nav_mode = new_mode
        wp_now = str(st.session_state.telemetry_history.iloc[-1]["Waypoint_ID"])
        append_operation("Mode Change", f"Switched navigation mode to {new_mode}", wp_now)

    new_conveyor = st.toggle("Waste Conveyor", value=st.session_state.conveyor_on)
    if new_conveyor != st.session_state.conveyor_on:
        st.session_state.conveyor_on = new_conveyor
        wp_now = str(st.session_state.telemetry_history.iloc[-1]["Waypoint_ID"])
        append_operation("Conveyor Toggle", f"Conveyor turned {'ON' if new_conveyor else 'OFF'}", wp_now)

    if st.button("Log Completed Work", use_container_width=True):
        log_completed_work()
        st.success("Completed work logged to logs/ folder.")

    if st.button("Emergency Stop", type="primary", use_container_width=True):
        st.session_state.nav_mode = "Emergency Stop"
        st.session_state.conveyor_on = False
        wp_now = str(st.session_state.telemetry_history.iloc[-1]["Waypoint_ID"])
        st.session_state.alert_count += 1
        append_operation(
            "Emergency Stop",
            "Emergency stop triggered; propulsion and conveyor halted",
            wp_now,
        )

    st.divider()
    with st.expander("About / Project Info"):
        st.text_input("Project Title", value="Autonomous Surface Vessel (ASV) for Floating Waste Collection")
        st.text_input("Team Members", value="Student Name 1, Student Name 2, Student Name 3")
        st.text_input("Project Guide", value="Prof. Guide Name, Dept. of ECE")
        st.text_input("College", value="P.E.S. College of Engineering, Mandya")

# ---------------------------------------------------------------------------
# Run One Simulation Tick When Live Mode Is Enabled
# ---------------------------------------------------------------------------
if live_sim:
    simulate_step()

hist = st.session_state.telemetry_history
latest = hist.iloc[-1]
active_wp_id = str(latest["Waypoint_ID"])
boat_lat = float(latest["Latitude"])
boat_lon = float(latest["Longitude"])

# ---------------------------------------------------------------------------
# Header & Report-Ready Mission Summary Block
# ---------------------------------------------------------------------------
st.title("Autonomous Surface Vessel (ASV) — Ground Station")
st.caption(
    f"Catamaran Hull | NEO-6M GPS & Waste Conveyor | Active Mode: {st.session_state.nav_mode} | Last Update: {latest['Timestamp']}"
)

total_dist_covered = round(float(hist["Step_Dist_m"].sum()), 1)
battery_used = round(max(0.0, float(st.session_state.initial_battery_pct) - float(latest["Battery_Pct"])), 1)

with st.container(border=True):
    st.subheader("Mission Summary (Report Snapshot)")
    summary_df = pd.DataFrame(
        {
            "Total Waste Items": [int(st.session_state.total_waste_collected)],
            "Distance Covered (m)": [total_dist_covered],
            "Battery Used (%)": [battery_used],
            "Final Bin Fill (%)": [int(latest["Bin_Pct"])],
        }
    )
    st.dataframe(summary_df, use_container_width=True, hide_index=True)

# ---------------------------------------------------------------------------
# PAGE 1: GPS WAYPOINTS
# ---------------------------------------------------------------------------
if selected_page == "1. GPS Waypoints":
    with st.container(border=True):
        st.subheader("GPS Navigation & Active Waypoint")
        c1, c2, c3, c4, c5 = st.columns(5)
        c1.metric("Latitude", f"{boat_lat:.6f}°")
        c2.metric("Longitude", f"{boat_lon:.6f}°")
        c3.metric("Active Waypoint", active_wp_id)
        c4.metric("Distance Left", f"{float(latest['Distance_m']):.1f} m")
        c5.metric("Speed", f"{float(latest['Speed_mps']):.2f} m/s")

    with st.container(border=True):
        st.subheader("Planned Waypoints Table")
        wp_display = WAYPOINTS_DF.copy()
        wp_display["Distance_m"] = wp_display.apply(
            lambda r: round(haversine_meters(boat_lat, boat_lon, float(r["Latitude"]), float(r["Longitude"])), 1),
            axis=1,
        )
        wp_display["Active"] = wp_display["ID"].apply(lambda wid: "ACTIVE" if wid == active_wp_id else "")
        st.dataframe(wp_display, use_container_width=True, hide_index=True)

    col_map, col_track = st.columns(2)
    with col_map:
        with st.container(border=True):
            st.subheader("Waypoints & Boat Map")
            wp_pts = pd.DataFrame(
                {
                    "lat": WAYPOINTS_DF["Latitude"],
                    "lon": WAYPOINTS_DF["Longitude"],
                    "size": [45] * len(WAYPOINTS_DF),
                    "color": [SKY_BLUE] * len(WAYPOINTS_DF),
                }
            )
            boat_pt = pd.DataFrame(
                {
                    "lat": [boat_lat],
                    "lon": [boat_lon],
                    "size": [110],
                    "color": [AMBER],
                }
            )
            st.map(
                pd.concat([wp_pts, boat_pt], ignore_index=True),
                latitude="lat",
                longitude="lon",
                size="size",
                color="color",
                zoom=16,
            )
            st.caption("Sky Blue: Waypoints | Amber: ASV Current Position")

    with col_track:
        with st.container(border=True):
            st.subheader("GPS Track History (Lat / Lon)")
            track_df = hist.set_index("Timestamp")[["Latitude", "Longitude"]]
            st.line_chart(track_df, color=[SKY_BLUE, AMBER])

# ---------------------------------------------------------------------------
# PAGE 2: TELEMETRY LOGGING
# ---------------------------------------------------------------------------
elif selected_page == "2. Telemetry Logging":
    with st.container(border=True):
        st.subheader("Logging Counters & Export")
        m1, m2, m3 = st.columns(3)
        m1.metric("Operations Logged", int(len(st.session_state.operations_history)))
        m2.metric("Completed Work Runs", int(len(st.session_state.completed_runs)))
        m3.metric("Telemetry Samples", int(len(hist)))

        if st.button("Save All Logs to logs/ Folder Now"):
            hist.to_csv(LOGS_DIR / "telemetry_history.csv", index=False)
            st.session_state.operations_history.to_csv(LOGS_DIR / "operations_history.csv", index=False)
            st.session_state.completed_runs.to_csv(LOGS_DIR / "completed_runs.csv", index=False)
            st.success("Saved telemetry_history.csv, operations_history.csv, and completed_runs.csv in logs/.")

        st.download_button(
            label="Export Telemetry History (CSV)",
            data=hist.to_csv(index=False).encode("utf-8"),
            file_name=f"asv_telemetry_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
            mime="text/csv",
        )

    with st.container(border=True):
        tab_ops, tab_runs, tab_tel = st.tabs(
            ["Operations History", "Completed Work Runs", "Telemetry History"]
        )
        with tab_ops:
            st.dataframe(st.session_state.operations_history.iloc[::-1], use_container_width=True, hide_index=True)
        with tab_runs:
            if st.session_state.completed_runs.empty:
                st.info("No completed work runs logged yet. Click 'Log Completed Work' in the sidebar.")
            else:
                st.dataframe(st.session_state.completed_runs.iloc[::-1], use_container_width=True, hide_index=True)
        with tab_tel:
            st.dataframe(hist.iloc[::-1], use_container_width=True, hide_index=True)

# ---------------------------------------------------------------------------
# PAGE 3: BATTERY, BIN & VEHICLE
# ---------------------------------------------------------------------------
elif selected_page == "3. Battery, Bin & Vehicle":
    col_bat, col_bin = st.columns(2)

    with col_bat:
        with st.container(border=True):
            st.subheader("Battery Monitoring")
            bat_pct = float(latest["Battery_Pct"])
            bat_v = float(latest["Battery_V"])
            b1, b2 = st.columns(2)
            b1.metric("Battery Level", f"{bat_pct:.1f}%")
            b2.metric("Battery Voltage", f"{bat_v:.2f} V")
            st.progress(max(0.0, min(1.0, bat_pct / 100.0)))
            if bat_pct <= 25.0:
                st.warning("Low Battery Warning (<=25%): Return ASV to dock and recharge.")
            else:
                st.caption("Battery level is above 25% threshold.")

    with col_bin:
        with st.container(border=True):
            st.subheader("Waste Bin Monitoring")
            bin_pct = int(latest["Bin_Pct"])
            st.metric("Bin Fill Level", f"{bin_pct}%")
            st.progress(max(0.0, min(1.0, bin_pct / 100.0)))
            if bin_pct >= 85:
                st.warning("Bin Full Warning (>=85%): Unload collected floating waste.")
            else:
                st.caption(f"Last detected item: {latest['Waste_Item']}")

    with st.container(border=True):
        st.subheader("Vehicle Status")
        v1, v2, v3, v4 = st.columns(4)
        v1.metric("Boat Status", str(latest["Boat_Status"]))
        v2.metric("Navigation Mode", st.session_state.nav_mode)
        v3.metric("Conveyor", "ON" if st.session_state.conveyor_on else "OFF")
        v4.metric("Speed", f"{float(latest['Speed_mps']):.2f} m/s")

        v5, v6, v7, v8 = st.columns(4)
        v5.metric("Active Waypoint", active_wp_id)
        v6.metric("Distance to WP", f"{float(latest['Distance_m']):.1f} m")
        v7.metric("Last Update", str(latest["Timestamp"]))
        v8.metric("Alert Count", int(st.session_state.alert_count))

# ---------------------------------------------------------------------------
# Schedule Next Refresh When Live Simulation Is Active
# ---------------------------------------------------------------------------
if live_sim:
    time.sleep(update_sec)
    st.rerun()