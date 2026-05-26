import streamlit as st
import time
import yaml
import serial  # pip install pyserial
import serial.tools.list_ports
import plotly.graph_objects as go
import numpy as np
import cv2

with open("config.yaml") as f:
    CFG = yaml.safe_load(f)

# --- PAGE CONFIGURATION ---
st.set_page_config(
    page_title="Mat-2",
    page_icon="🤖",
    layout="wide"
)

st.markdown("""
<style>
    /* ── Root ─────────────────────────────────────────── */
    .stApp { background: #0d1117; }
    .main > .block-container { padding-top: 1rem; max-width: 1400px; }

    /* ── Typography ───────────────────────────────────── */
    h1 { font-size: 1.4rem !important; font-weight: 600 !important; color: #e6edf3 !important; }
    .stSubheader { font-size: 1rem !important; font-weight: 600 !important;
                   color: #7ee787 !important; padding: 0 !important; margin: 0 0 0.5rem 0 !important; }
    label, .stMarkdown, p, div, span { color: #b1bac4 !important; }
    hr { border-color: #30363d !important; margin: 0.8rem 0 !important; }

    /* ── Sidebar ──────────────────────────────────────── */
    section[data-testid="stSidebar"] {
        background: #161b22 !important;
        border-right: 1px solid #30363d;
        min-width: 260px;
    }
    section[data-testid="stSidebar"] > div { padding: 1rem 0.8rem; }
    section[data-testid="stSidebar"] h2 {
        font-size: 0.7rem !important; font-weight: 600 !important;
        color: #8b949e !important; text-transform: uppercase; letter-spacing: 0.06em;
        padding-bottom: 0 !important; margin: 1rem 0 0.4rem 0 !important;
    }
    section[data-testid="stSidebar"] .stButton button {
        background: #21262d !important; border: 1px solid #30363d !important;
        color: #e6edf3 !important; border-radius: 6px !important;
        font-size: 0.82rem !important; padding: 0.35rem 0.7rem !important;
        transition: 0.1s;
    }
    section[data-testid="stSidebar"] .stButton button:hover {
        background: #30363d !important; border-color: #58a6ff !important;
    }
    section[data-testid="stSidebar"] .stButton button[kind="primary"] {
        background: #238636 !important; border-color: #238636 !important;
        color: #fff !important; font-weight: 500 !important;
    }
    section[data-testid="stSidebar"] .stButton button[kind="primary"]:hover {
        background: #2ea043 !important;
    }
    section[data-testid="stSidebar"] button[key="mock_btn"] {
        background: #2d1b1b !important; border-color: #582d2d !important;
        font-size: 1rem !important; font-weight: 600 !important; padding: 0.6rem 0 !important;
    }
    section[data-testid="stSidebar"] button[key="mock_btn"]:hover {
        background: #3d2222 !important; border-color: #da3633 !important;
    }

    /* ── Main buttons ─────────────────────────────────── */
    .stButton button {
        background: #21262d !important; border: 1px solid #30363d !important;
        color: #e6edf3 !important; border-radius: 6px !important;
        font-size: 0.82rem !important; padding: 0.35rem 0.7rem !important;
        transition: 0.1s;
    }
    .stButton button:hover { background: #30363d !important; border-color: #58a6ff !important; }
    .stButton button[kind="primary"] {
        background: #238636 !important; border-color: #238636 !important;
        color: #fff !important; font-weight: 500 !important;
    }
    .stButton button[kind="primary"]:hover { background: #2ea043 !important; }
    .stButton button[kind="secondary"] {
        background: transparent !important; border-color: #58a6ff !important;
        color: #58a6ff !important;
    }
    .stButton button[kind="secondary"]:hover { background: rgba(88,166,255,0.1) !important; }
    .stButton button:disabled { opacity: 0.3 !important; }

    /* ── Inputs ───────────────────────────────────────── */
    div[data-baseweb="select"] > div, div[data-baseweb="input"] > div, input {
        background: #0d1117 !important; border: 1px solid #30363d !important;
        color: #e6edf3 !important; border-radius: 6px !important;
    }
    div[data-baseweb="select"] > div:hover, div[data-baseweb="input"] > div:hover {
        border-color: #58a6ff !important;
    }
    .st-bw, .st-bv, .st-bu, .st-bt { background: transparent !important; }

    /* ── Terminal ─────────────────────────────────────── */
    textarea {
        background: #0d1117 !important; border: 1px solid #30363d !important;
        color: #7ee787 !important; border-radius: 6px !important;
        font-family: "JetBrains Mono","Fira Code",monospace !important;
        font-size: 0.8rem !important;
    }

    /* ── Expander ─────────────────────────────────────── */
    div[data-testid="stExpander"] {
        background: #161b22; border: 1px solid #30363d; border-radius: 8px;
    }
    div[data-testid="stExpander"] summary span { color: #7ee787 !important; font-weight: 500; }

    /* ── Misc ─────────────────────────────────────────── */
    div[data-testid="stProgress"] > div > div { background: #238636 !important; }
    .stAlert { background: #161b22 !important; border: 1px solid #30363d !important;
               color: #e6edf3 !important; border-radius: 6px !important; }
    .stPlotlyChart { background: transparent !important; }
</style>
""", unsafe_allow_html=True)

# --- SESSION STATE INITIALIZATION ---
if "terminal_log" not in st.session_state:
    st.session_state.terminal_log = []
if "serial_conn" not in st.session_state:
    st.session_state.serial_conn = None
if "scan_map" not in st.session_state:
    st.session_state.scan_map = None  # (xs, ys, grid) after scan

class MockSerial:
    is_open = True
    def __init__(self):
        self._buf = [b"OK.\n"]
    def reset_input_buffer(self):
        self._buf = [b"OK.\n"]
    def write(self, data):
        cmd = data.decode().strip().upper()
        if cmd == "M101":
            self._buf = [b"H:42\n", b"OK.\n"]
        else:
            self._buf = [b"OK.\n"]
    def readline(self):
        return self._buf.pop(0) if self._buf else b"OK.\n"
    def close(self): pass

def log_to_terminal(msg):
    if msg:
        st.session_state.terminal_log.append(msg)

# --- SERIAL COMMUNICATION HELPER ---
def send_gcode_blocking(command):
    """
    Sends a G-code line, blocks execution, and waits for 'ok' from the controller.
    """
    if not command.strip():
        return None
    
    formatted_cmd = command.strip().upper()
    log_to_terminal(f"➔ {formatted_cmd}")
    
    # --- REAL SERIAL IMPLEMENTATION ---
    if st.session_state.serial_conn and st.session_state.serial_conn.is_open:
        try:
            # Clear input buffers to ensure we get a fresh response
            st.session_state.serial_conn.reset_input_buffer()
            
            # Send command with newline character
            st.session_state.serial_conn.write(f"{formatted_cmd}\n".encode('utf-8'))
            
            # Read response lines until we get 'OK.' from the firmware
            response_lines = []
            
            while True:
                line = st.session_state.serial_conn.readline().decode('utf-8').strip()
                if line:
                    response_lines.append(line)
                    if line == "OK.":
                        break
                
                # Timeout — no data and already got something, or first empty line
                if not line:
                    if response_lines:
                        break
                    # First read with nothing yet — keep waiting (timeout handled by Serial)
                    if len(response_lines) == 0:
                        break
            
            response_str = " | ".join(response_lines)
            return f"📥 {response_str}"
            
        except Exception as e:
            return f"❌ Serial Error: {str(e)}"
            
    # --- SIMULATED SERIAL (If no physical hardware is plugged in) ---
    else:
        time.sleep(0.4) # Simulate machine latency
        return "📥 OK"

# --- SIDEBAR: CONNECTION & SYSTEM STATUS ---
with st.sidebar:
    st.header("🔌 Connection Settings")
    ports = [p.device for p in serial.tools.list_ports.comports()]
    port = st.selectbox("Serial Port", ports if ports else ["No ports found"])
    baud_opts = [9600, 115200, 250000]
    baudrate = st.selectbox("Baud Rate", baud_opts, index=baud_opts.index(CFG["serial"]["baudrate"]))
    
    # Connection logic toggles
    if st.session_state.serial_conn is None:
        if st.button("🔌 Connect Machine", use_container_width=True, type="primary"):
            try:
                st.session_state.serial_conn = serial.Serial(port, baudrate, timeout=CFG["serial"]["timeout"])
                log_to_terminal(f" Connected to {port} at {baudrate} baud.")
                st.rerun()
            except Exception as e:
                st.error(f"Failed to connect: {e}")
    else:
        if st.button("❌ Disconnect Machine", use_container_width=True):
            if hasattr(st.session_state.serial_conn, 'close'):
                st.session_state.serial_conn.close()
            st.session_state.serial_conn = None
            log_to_terminal("Machine disconnected.")
            st.rerun()
            
    if st.button("🧪 SIMULATE (Mock)", key="mock_btn", use_container_width=True):
        st.session_state.serial_conn = MockSerial()
        log_to_terminal(" Connected in simulation mode (MockSerial).")
        st.rerun()

    st.markdown("---")
    st.header("⚙️ Motor Power")
    col_m17, col_m18 = st.columns(2)
    is_connected = st.session_state.serial_conn is not None
    
    with col_m17:
        if st.button("🔓 Enable (M17)", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking("M17")
            log_to_terminal(res)
    with col_m18:
        if st.button("🔒 Disable (M18)", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking("M18")
            log_to_terminal(res)

# --- MAIN INTERFACE ---
st.title("🤖 Mat-2 — Soil Scanner")

if not is_connected:
    st.warning("⚠️ Please connect to the machine via the sidebar to enable controls.")

col_controls, col_terminal = st.columns([3, 2])

with col_controls:
    st.subheader("🕹️ Manual Control (Jogging)")
    
    if st.button("🏠 Home All Axes (G28)", type="secondary", use_container_width=True, disabled=not is_connected):
        res = send_gcode_blocking("G28")
        log_to_terminal(res)
        
    st.markdown("---")
    
    col_step, col_feed = st.columns(2)
    with col_step:
        step_size = st.number_input("Step Size (mm)", min_value=0.1, max_value=100.0,
                                     value=CFG["jogging"]["step_size"], step=1.0)
    with col_feed:
        feedrate = st.number_input("Feedrate (G1 F...)", min_value=1, max_value=5000,
                                   value=CFG["jogging"]["feedrate"])

    st.markdown("#### **XY Move**")
    pad_l, pad_c, pad_r = st.columns([1, 1, 1])
    
    with pad_c:
        if st.button("🔼 Y+", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking(f"G1 Y{step_size} F{feedrate}")
            log_to_terminal(res)
            
    with pad_l:
        if st.button("◀️ X-", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking(f"G1 X-{step_size} F{feedrate}")
            log_to_terminal(res)
            
    with pad_r:
        if st.button("▶️ X+", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking(f"G1 X{step_size} F{feedrate}")
            log_to_terminal(res)
            
    with pad_c:
        if st.button("🔽 Y-", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking(f"G1 Y-{step_size} F{feedrate}")
            log_to_terminal(res)

    st.markdown("---")
    st.markdown("#### **Z Move**")
    z_col1, z_col2 = st.columns(2)
    with z_col1:
        if st.button("⏫ Z+ (Down)", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking(f"G1 Z{step_size} F{feedrate}")
            log_to_terminal(res)
    with z_col2:
        if st.button("⏬ Z- (Up)", use_container_width=True, disabled=not is_connected):
            res = send_gcode_blocking(f"G1 Z-{step_size} F{feedrate}")
            log_to_terminal(res)

    st.markdown("---")
    st.subheader("🔬 Bed Scanning")

    col_scan_x, col_scan_y = st.columns(2)
    with col_scan_x:
        scan_x0 = st.number_input("X Start (mm)", value=0.0, step=10.0)
        scan_x1 = st.number_input("X End (mm)", value=200.0, step=10.0)
    with col_scan_y:
        scan_y0 = st.number_input("Y Start (mm)", value=0.0, step=10.0)
        scan_y1 = st.number_input("Y End (mm)", value=400.0, step=10.0)

    col_scan_params = st.columns(3)
    with col_scan_params[0]:
        scan_step = st.number_input("Step (mm)", min_value=1.0, value=50.0, step=10.0)
    with col_scan_params[1]:
        scan_z_probe = st.number_input("Probe Z (mm)", value=30.0, step=1.0)
    with col_scan_params[2]:
        scan_z_safe = st.number_input("Safe Z (mm)", value=0.0, step=1.0)

    col_scan_feed = st.columns(2)
    with col_scan_feed[0]:
        scan_feed_xy = st.number_input("XY Feed (mm/min)", min_value=1, value=2000, step=500)
    with col_scan_feed[1]:
        scan_feed_z = st.number_input("Z Feed (mm/min)", min_value=1, value=500, step=100)

    if st.button("▶️ Start Scan", type="primary", use_container_width=True, disabled=not is_connected):
        log_to_terminal("--- Scan started ---")
        x0, x1 = min(scan_x0, scan_x1), max(scan_x0, scan_x1)
        y0, y1 = min(scan_y0, scan_y1), max(scan_y0, scan_y1)
        xs = [round(x0 + i * scan_step, 1) for i in range(int((x1 - x0) / scan_step) + 1)]
        if xs[-1] < x1:
            xs.append(round(x1, 1))
        ys = [round(y0 + i * scan_step, 1) for i in range(int((y1 - y0) / scan_step) + 1)]
        if ys[-1] < y1:
            ys.append(round(y1, 1))

        progress = st.progress(0, text="Scanning...")
        total = len(xs) * len(ys)
        count = 0
        grid = np.full((len(ys), len(xs)), np.nan)
        for row, y in enumerate(ys):
            x_range = xs if row % 2 == 0 else reversed(xs)
            for col_offset, x in enumerate(x_range):
                col = xs.index(x)
                send_gcode_blocking(f"G0 Z{scan_z_safe}")
                send_gcode_blocking(f"G0 X{x} Y{y}")
                send_gcode_blocking(f"G1 Z{scan_z_probe} F{scan_feed_z}")
                resp = send_gcode_blocking("M101")
                try:
                    hum = int(resp.split("H:")[1].split()[0])
                except Exception:
                    hum = -1
                grid[row, col] = hum
                count += 1
                progress.progress(count / total, text=f"({x:.0f},{y:.0f}) H={hum}")
        send_gcode_blocking(f"G0 Z{scan_z_safe}")
        progress.empty()
        st.session_state.scan_map = (xs, ys, grid)
        log_to_terminal("--- Scan complete ---")
        st.rerun()

with col_terminal:
    st.subheader("📟 Machine Console")
    
    with st.form("command_form", clear_on_submit=True):
        cmd_input = st.text_input("Send Custom G-Code", disabled=not is_connected)
        submit_btn = st.form_submit_button("Send Command", use_container_width=True)
        
        if submit_btn and cmd_input:
            res = send_gcode_blocking(cmd_input)
            log_to_terminal(res)
            st.rerun()

    # Log Terminal with clear visual tracking of Tx/Rx strings
    st.text_area(
        label="Terminal Output",
        value="\n".join(st.session_state.terminal_log[::-1]), 
        height=350,
        disabled=True
    )
    
    dcol1, dcol2 = st.columns(2)
    with dcol1:
        log_text = "\n".join(st.session_state.terminal_log)
        st.download_button("📥 Download Log", data=log_text, file_name="mat2_log.txt",
                           mime="text/plain", use_container_width=True, disabled=not st.session_state.terminal_log)
    with dcol2:
        if st.button("🗑️ Clear Logs", use_container_width=True):
            st.session_state.terminal_log = []
            st.rerun()

# --- PLANT HEALTH VISION ---
import vision.plant_detector as vd

with st.expander("🌱 Plant Health"):
    tab_upload, tab_camera = st.tabs(["Upload Image", "Camera"])
    with tab_upload:
        uploaded = st.file_uploader("Choose a plant image", type=["jpg", "jpeg", "png"])
        if uploaded:
            buf = np.frombuffer(uploaded.read(), np.uint8)
            img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            st.image(img, caption="Original", use_container_width=True)
            if st.button("🔍 Detect Plants", key="detect_upload"):
                with st.spinner("Running YOLO..."):
                    plants = vd.detect_plants(img, conf=CFG["vision"]["confidence"], exclude_labels=CFG["vision"].get("exclude_labels"))
                annotated = vd.annotate_image(img, plants)
                st.image(annotated, caption="Detection Results", use_container_width=True)
                if plants:
                    for p in plants:
                        st.markdown(f"- **#{p['id']} {p['label']}** `{p['confidence']:.0%}` — Health: **{p['health']}%**")
                else:
                    st.info("No plants detected.")
    with tab_camera:
        cam_img = st.camera_input("Take a picture")
        if cam_img:
            buf = np.frombuffer(cam_img.read(), np.uint8)
            img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            if st.button("🔍 Detect Plants", key="detect_cam"):
                with st.spinner("Running YOLO..."):
                    plants = vd.detect_plants(img, conf=CFG["vision"]["confidence"], exclude_labels=CFG["vision"].get("exclude_labels"))
                annotated = vd.annotate_image(img, plants)
                st.image(annotated, use_container_width=True)
                if plants:
                    for p in plants:
                        st.markdown(f"- **#{p['id']} {p['label']}** `{p['confidence']:.0%}` — Health: **{p['health']}%**")
                else:
                    st.info("No plants detected.")

# --- SCAN HEATMAP DISPLAY ---
if st.session_state.scan_map is not None:
    xs, ys, grid = st.session_state.scan_map

    with st.expander("🗺️ Humidity Map", expanded=True):
        hover = f"<b>X</b>: %{{x}} mm<br><b>Y</b>: %{{y}} mm<br><b>Moisture</b>: %{{z}}%"
        fig = go.Figure(data=go.Heatmap(
            z=grid[::-1],
            x=xs,
            y=ys[::-1],
            colorscale=[[0, "#d73027"], [0.25, "#f46d43"], [0.5, "#fee08b"],
                        [0.75, "#a6d96a"], [1, "#1a9850"]],
            zmin=0, zmax=100,
            text=np.flipud(grid).astype(int).astype(str),
            texttemplate="%{text}",
            textfont={"size": 14, "color": "black"},
            hovertemplate=hover,
            hoverongaps=False,
        ))
        fig.update_layout(
            title="Soil Moisture Map",
            xaxis_title="X (mm)",
            yaxis_title="Y (mm)",
            width=700, height=500,
            margin=dict(l=60, r=60, t=60, b=60),
            paper_bgcolor="rgba(0,0,0,0)",
            plot_bgcolor="rgba(0,0,0,0)",
            font=dict(size=12),
        )
        fig.update_xaxes(side="bottom", dtick=abs(xs[1] - xs[0]) if len(xs) > 1 else 1)
        fig.update_yaxes(dtick=abs(ys[1] - ys[0]) if len(ys) > 1 else 1)
        st.plotly_chart(fig, use_container_width=True)

        if st.button("🗑️ Clear Map"):
            st.session_state.scan_map = None
            st.rerun()
