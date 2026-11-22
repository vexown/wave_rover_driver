/******************************************************************************
 * @file HTML_page.c
 * @brief Defines the HTML page content for the web server component.
 * 
 ******************************************************************************/

/*******************************************************************************/
/*                                 INCLUDES                                    */
/*******************************************************************************/
/*    Include headers required for the definitions/implementation in *this*    */
/* source file. This typically includes this module's own header("template.h") */
/*      and any headers needed for function bodies, static variables, etc.     */
/*******************************************************************************/

/*******************************************************************************/
/*                                  MACROS                                     */
/*******************************************************************************/

/*******************************************************************************/
/*                                DATA TYPES                                   */
/*******************************************************************************/

/*******************************************************************************/
/*                     GLOBAL FUNCTION DECLARATIONS                            */
/*******************************************************************************/
/*  for function defined in some other .c files, to be used here. Use extern.  */
/*******************************************************************************/

/*******************************************************************************/
/*                     GLOBAL VARIABLES DECLARATIONS                           */
/*******************************************************************************/
/*  for variables defined in some other .c files, to be used here. Use extern. */
/*******************************************************************************/

/*******************************************************************************/
/*                     GLOBAL VARIABLES DEFINITIONS                            */
/*******************************************************************************/
/*    for variables defined in this .c file, to be used in other .c files.     */
/*******************************************************************************/

/******************************************************************************
 * NOTE: The HTML_PAGE string uses a C++11 raw string literal (R"rawliteral(...)" syntax).
 * This allows embedding multi-line HTML, CSS, and JavaScript directly in the source code
 * without escaping quotes, backslashes, or newlines. Although this file has a .c extension,
 * it must be compiled as C++ for this feature to work.
 ******************************************************************************/
const char *HTML_PAGE = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <title>Wave Rover Control</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
    :root {
        --primary: #00bcd4;
        --primary-dark: #008ba3;
        --danger: #f44336;
        --danger-dark: #d32f2f;
        --warning: #ff9800;
        --warning-dark: #f57c00;
        --bg-color: #121212;
        --panel-bg: #1e1e1e;
        --text-color: #e0e0e0;
        --glow: 0 0 10px rgba(0, 188, 212, 0.7);
    }
    
    * {
        box-sizing: border-box;
        margin: 0;
        padding: 0;
    }
    
    body {
        font-family: 'Segoe UI', 'Roboto', sans-serif;
        text-align: center;
        background-color: var(--bg-color);
        color: var(--text-color);
        padding: 20px;
        min-height: 100vh;
        display: flex;
        flex-direction: column;
    }
    
    .header {
        margin-bottom: 30px;
        position: relative;
    }
    
    h1 {
        font-weight: 700;
        letter-spacing: 2px;
        margin-bottom: 15px;
        font-size: 2.2rem;
        text-transform: uppercase;
        color: var(--primary);
        text-shadow: var(--glow);
    }
    
    .control-panel {
        background-color: var(--panel-bg);
        border-radius: 15px;
        padding: 20px;
        margin: 0 auto 30px;
        max-width: 500px;
        box-shadow: 0 10px 20px rgba(0, 0, 0, 0.5);
        border: 1px solid rgba(0, 188, 212, 0.3);
    }
    
    .grid-container {
        display: grid;
        grid-template-columns: repeat(3, 1fr);
        grid-gap: 15px;
        margin-bottom: 20px;
    }
    
    .btn {
        display: inline-block;
        padding: 15px 10px;
        font-size: 16px;
        font-weight: bold;
        cursor: pointer;
        text-align: center;
        text-decoration: none;
        outline: none;
        color: white;
        background-color: var(--primary);
        border: none;
        border-radius: 10px;
        box-shadow: 0 5px var(--primary-dark);
        transition: all 0.2s ease;
        text-transform: uppercase;
        letter-spacing: 1px;
        /* Prevent text selection on rapid clicks */
        user-select: none;
        -webkit-user-select: none;
        -moz-user-select: none;
        -ms-user-select: none;
    }
    
    .btn:hover {
        box-shadow: 0 5px var(--primary-dark), 0 0 15px rgba(0, 188, 212, 0.5);
    }
    
    .btn:active {
        background-color: var(--primary-dark);
        box-shadow: 0 2px var(--primary-dark);
        transform: translateY(3px);
    }
    
    .btn.stop-btn { /* Renamed from .stop for clarity */
        background-color: var(--danger);
        box-shadow: 0 5px var(--danger-dark);
    }
    
    .btn.stop-btn:hover {
        box-shadow: 0 5px var(--danger-dark), 0 0 15px rgba(244, 67, 54, 0.5);
    }
    
    .btn.stop-btn:active {
        background-color: var(--danger-dark);
        box-shadow: 0 2px var(--danger-dark);
    }
    
    .btn.ota {
        background-color: var(--warning);
        box-shadow: 0 5px var(--warning-dark);
        margin-top: 10px;
        padding: 12px 20px;
    }
    
    .btn.ota:hover {
        box-shadow: 0 5px var(--warning-dark), 0 0 15px rgba(255, 152, 0, 0.5);
    }
    
    .btn.ota:active {
        background-color: var(--warning-dark);
        box-shadow: 0 2px var(--warning-dark);
    }
    
    .icon {
        font-size: 24px;
        margin-bottom: 5px;
        pointer-events: none; /* Prevent icon interfering with button events */
    }
    
    #status {
        margin-top: 20px;
        padding: 15px;
        font-style: italic;
        color: #aaa;
        background-color: rgba(0, 0, 0, 0.3);
        border-radius: 8px;
        max-width: 500px;
        margin: 0 auto;
        word-wrap: break-word;
        position: relative;
        border-left: 3px solid var(--primary);
    }
    
    #status::before {
        content: "STATUS";
        position: absolute;
        top: -10px;
        left: 10px;
        background-color: var(--panel-bg);
        padding: 0 8px;
        font-size: 12px;
        color: var(--primary);
        letter-spacing: 1px;
    }
    
    .footer {
        margin-top: 30px;
        font-size: 12px;
        color: #666;
        margin-top: auto;
    }
        
    .chart-container {
        background-color: var(--panel-bg);
        border-radius: 15px;
        padding: 20px;
        margin: 0 auto 30px;
        max-width: 800px;
        box-shadow: 0 10px 20px rgba(0, 0, 0, 0.5);
        border: 1px solid rgba(0, 188, 212, 0.3);
    }
    
    .chart-title {
        color: var(--primary);
        font-size: 1.5rem;
        margin-bottom: 15px;
        text-transform: uppercase;
        letter-spacing: 1px;
        text-align: center;
    }
    
    .chart-grid {
        display: grid;
        grid-template-columns: 1fr 1fr;
        grid-gap: 20px;
    }
    
    .orientation-grid {
        display: flex;
        justify-content: center;
        grid-gap: 20px;
    }
    
    .chart-section {
        background-color: rgba(0, 0, 0, 0.3);
        padding: 15px;
        border-radius: 8px;
        border-left: 3px solid var(--primary);
        height: 300px;
        position: relative;
    }
    
    .orientation-section {
        background-color: rgba(0, 0, 0, 0.3);
        padding: 15px;
        border-radius: 8px;
        border-left: 3px solid var(--primary);
        min-height: 300px;
        position: relative;
        max-width: 400px;
        width: 100%;
    }
    
    .chart-section h3 {
        color: var(--primary);
        font-size: 1rem;
        margin-bottom: 10px;
        text-transform: uppercase;
        letter-spacing: 1px;
        text-align: center;
    }
    
    .orientation-section h3 {
        color: var(--primary);
        font-size: 1rem;
        margin-bottom: 10px;
        text-transform: uppercase;
        letter-spacing: 1px;
        text-align: center;
    }
    
    .chart-canvas {
        width: 100% !important;
        height: calc(100% - 40px) !important;
    }
    
    .status-table {
        width: 100%;
        border-collapse: collapse;
        text-align: left;
    }

    .status-table th, .status-table td {
        padding: 8px 10px;
        border-bottom: 1px solid rgba(0, 188, 212, 0.2);
    }

    .status-table th {
        color: var(--primary);
        text-transform: uppercase;
        font-size: 0.8rem;
        letter-spacing: 1px;
    }

    .node-state {
        font-weight: bold;
        white-space: nowrap;
    }

    .node-state.online  { color: #4caf50; }
    .node-state.offline { color: #f44336; }
    .node-state.never   { color: #9e9e9e; }

    .battery-line {
        padding: 8px 10px;
    }

    .battery-line .limit { color: #f44336; font-weight: bold; }

    .connection-status {
        text-align: center;
        padding: 10px;
        border-radius: 5px;
        margin-bottom: 15px;
        font-weight: bold;
        text-transform: uppercase;
        letter-spacing: 1px;
    }
    
    .connection-status.connected {
        background-color: rgba(76, 175, 80, 0.2);
        color: #4caf50;
        border: 1px solid #4caf50;
    }
    
    .connection-status.disconnected {
        background-color: rgba(244, 67, 54, 0.2);
        color: #f44336;
        border: 1px solid #f44336;
    }
    
    .battery-container {
        position: absolute;
        top: 0;
        right: 15px;
        display: flex;
        align-items: center;
        font-size: 14px;
    }
    
    .battery-level {
        width: 30px;
        height: 15px;
        border: 2px solid #555;
        border-radius: 3px;
        margin-left: 5px;
        position: relative;
    }
    
    .battery-level::after {
        content: "";
        position: absolute;
        top: 2px;
        bottom: 2px;
        left: 2px;
        width: 66%; /* Example level */
        background-color: var(--primary);
        border-radius: 1px;
    }
    
    /* Orientation Values Styles */
    .orientation-values {
        display: flex;
        flex-direction: column;
        gap: 20px;
        padding: 10px;
    }
    
    .orientation-item {
        display: flex;
        flex-direction: column;
        align-items: center;
        background-color: rgba(0, 0, 0, 0.2);
        border-radius: 8px;
        padding: 15px;
        border: 1px solid rgba(0, 188, 212, 0.2);
    }
    
    .orientation-label {
        font-size: 14px;
        font-weight: bold;
        color: var(--primary);
        margin-bottom: 5px;
        letter-spacing: 1px;
    }
    
    .orientation-value {
        font-size: 28px;
        font-weight: bold;
        color: var(--text-color);
        margin-bottom: 10px;
        text-shadow: 0 0 5px rgba(0, 188, 212, 0.3);
    }
    
    .orientation-bar {
        width: 200px;
        height: 6px;
        background-color: rgba(255, 255, 255, 0.1);
        border-radius: 3px;
        position: relative;
        margin-bottom: 10px;
    }
    
    .orientation-indicator {
        height: 100%;
        background-color: var(--primary);
        border-radius: 3px;
        transition: width 0.3s ease;
        box-shadow: 0 0 10px rgba(0, 188, 212, 0.5);
        position: absolute;
        left: 50%;
        transform: translateX(-50%);
    }
    
    /* Compass Styles */
    .orientation-compass {
        width: 80px;
        height: 80px;
        border-radius: 50%;
        background: radial-gradient(circle, rgba(0, 188, 212, 0.1), rgba(0, 0, 0, 0.3));
        border: 2px solid var(--primary);
        position: relative;
        margin-top: 10px;
    }
    
    .compass-needle {
        position: absolute;
        top: 10px;
        left: 50%;
        transform: translateX(-50%);
        width: 2px;
        height: 30px;
        background: linear-gradient(to bottom, #ff4444, #fff);
        border-radius: 1px;
        transform-origin: bottom center;
        transition: transform 0.3s ease;
        box-shadow: 0 0 5px rgba(255, 68, 68, 0.5);
    }
    
    .compass-labels {
        position: absolute;
        width: 100%;
        height: 100%;
    }
    
    .compass-n, .compass-s, .compass-e, .compass-w {
        position: absolute;
        font-size: 12px;
        font-weight: bold;
        color: var(--text-color);
    }
    
    .compass-n { top: 5px; left: 50%; transform: translateX(-50%); }
    .compass-s { bottom: 5px; left: 50%; transform: translateX(-50%); }
    .compass-e { right: 5px; top: 50%; transform: translateY(-50%); }
    .compass-w { left: 5px; top: 50%; transform: translateY(-50%); }
    
    /* Responsive design */
    @media (max-width: 500px) {
        .grid-container {
        grid-gap: 10px;
        }
        
        .btn {
        padding: 12px 8px;
        font-size: 14px;
        }
        
        h1 {
        font-size: 1.8rem;
        }
        
        .orientation-section {
        max-width: 100%;
        }
        
        .orientation-section {
        min-height: 200px;
        }
        
        .chart-container {
        padding: 15px;
        }
        
        .orientation-bar {
        width: 150px;
        }
    }
    </style>
</head>

<body>
    <div class="header">
        <h1>Wave Rover Control</h1>
        <div class="battery-container">
        <span>Battery</span>
        <div class="battery-level"></div>
        </div>
    </div>
    
    <div class="control-panel">
        <div class="grid-container">
            <div class="grid-item"></div>
            <div class="grid-item">
                <button id="btn-forward" class="btn motor-btn" data-direction="forward" style="width: 70px; height: 70px;">
                    <div class="icon">↑</div>
                </button>
            </div>
            <div class="grid-item"></div>

            <div class="grid-item">
                <button id="btn-left" class="btn motor-btn" data-direction="left" style="width: 70px; height: 70px;">
                    <div class="icon">←</div>
                </button>
            </div>
            <div class="grid-item">
                    <button id="btn-stop" class="btn stop-btn" style="width: 70px; height: 70px;">
                    <div class="icon">■</div>
                </button>
            </div>
            <div class="grid-item">
                <button id="btn-right" class="btn motor-btn" data-direction="right" style="width: 70px; height: 70px;">
                    <div class="icon">→</div>
                </button>
            </div>

            <div class="grid-item"></div>
            <div class="grid-item">
                <button id="btn-backward" class="btn motor-btn" data-direction="backward" style="width: 70px; height: 70px;">
                    <div class="icon">↓</div>
                </button>
            </div>
            <div class="grid-item"></div>
        </div>
    
        <button id="btn-ota" class="btn ota">Update Firmware</button>
        <br>
        <button id="btn-reset" class="btn ota" style="margin-top: 10px;" onclick="resetDevice()">Soft Reset</button>

    </div>
    
    <!-- Status of all controllers of the robot -->
    <div class="chart-container">
        <div class="chart-title">Status</div>
        <table class="status-table">
            <thead>
                <tr><th>Controller</th><th>State</th><th>Firmware</th><th>Uptime</th><th>Details</th></tr>
            </thead>
            <tbody id="status-rows">
                <tr><td colspan="5">Waiting for data...</td></tr>
            </tbody>
        </table>
        <div class="battery-line" id="battery-line">Battery: waiting for data...</div>
    </div>

    <!-- Live Orientation Panel -->
    <div class="chart-container">
        <div class="chart-title">Robot Orientation</div>
        <div class="connection-status disconnected" id="ws-status">WebSocket Disconnected</div>
        <div class="orientation-grid">
            <div class="orientation-section">
                <h3>Orientation Values</h3>
                <div class="orientation-values">
                    <div class="orientation-item">
                        <div class="orientation-label">ROLL</div>
                        <div class="orientation-value" id="roll-value">0.0°</div>
                        <div class="orientation-bar">
                            <div class="orientation-indicator" id="roll-indicator"></div>
                        </div>
                    </div>
                    <div class="orientation-item">
                        <div class="orientation-label">PITCH</div>
                        <div class="orientation-value" id="pitch-value">0.0°</div>
                        <div class="orientation-bar">
                            <div class="orientation-indicator" id="pitch-indicator"></div>
                        </div>
                    </div>
                    <div class="orientation-item">
                        <div class="orientation-label">YAW</div>
                        <div class="orientation-value" id="yaw-value">0.0°</div>
                        <div class="orientation-compass" id="yaw-compass">
                            <div class="compass-needle"></div>
                            <div class="compass-labels">
                                <span class="compass-n">N</span>
                                <span class="compass-s">S</span>
                                <span class="compass-e">E</span>
                                <span class="compass-w">W</span>
                            </div>
                        </div>
                    </div>
                </div>
            </div>
        </div>
    </div>
    
    <div id="status">Initializing systems...</div>
    
    <div class="footer">Wave Rover Control Panel v2.0</div>

    <script>
        // --- Debounce Configuration ---
        const DEBOUNCE_PRESS_DELAY = 50;   // ms: Ignore presses faster than this
        const DEBOUNCE_RELEASE_DELAY = 150; // ms: Refractory period after release before new press allowed
        // While a button is held the command is resent at this interval. In ESP-NOW mode the
        // motor controller stops by itself when commands stop arriving, so this must stay well
        // below its timeout (see the wave_rover_motor_driver repo). If the page/WiFi dies, the
        // repeats stop and so does the rover.
        const COMMAND_REPEAT_INTERVAL = 50; // ms

        // --- State Variables ---
        let commandSequenceNumber = 0; // For tracking command sequence to prevent out-of-sequence command processing on receiving side
        // Random id per page load. The counter above restarts on every load, so the server uses this to tell
        // a new page apart from stale requests of the current one.
        const sessionId = Math.random().toString(36).slice(2, 10);
        let canSendCommand = true;
        let pressTimeout = null;
        let releaseTimeout = null;
        let isTouching = false; // Prevent firing mouse events after touch events
        let repeatInterval = null; // Resends the held direction every COMMAND_REPEAT_INTERVAL
        let repeatInFlight = false; // A repeated command is still waiting for its response

        // --- Core Command Function ---
        function sendCmd(dir, quiet = false) {
            commandSequenceNumber++; // Increment command sequence number for each command sent
            const currentSeq = commandSequenceNumber; // Capture current sequence number for logging

            // Send command to server including the sequence number
            if (!quiet) console.log(`Sending Command: ${dir} (Seq: ${currentSeq})`); // Log with sequence
            return fetch(`/control?dir=${dir}&seq=${currentSeq}&sid=${sessionId}`)
                .then(response => response.text())
                .then(data => {
                    if (!quiet) console.log(`Command sent: ${dir} (Seq: ${currentSeq}), Response: ${data}`);
                })
                .catch(error => {
                    console.error(`Error sending command ${dir} (Seq: ${currentSeq}):`, error);
                    document.getElementById('status').innerText = 'Communication error: Failed to send command';
                });
        }

        // --- Debounced Event Handlers ---
        function handlePress(direction) {
            clearTimeout(pressTimeout);   // Clear any pending press timeout
            clearTimeout(releaseTimeout); // Clear refractory period timeout

            if (canSendCommand) {
                sendCmd(direction);
                canSendCommand = false; // Prevent immediate re-trigger

                // Keep resending while held. Skip a tick if the previous repeat hasn't been
                // answered yet so requests don't pile up when WiFi is slow.
                clearInterval(repeatInterval);
                repeatInFlight = false;
                repeatInterval = setInterval(() => {
                    if (repeatInFlight) return;
                    repeatInFlight = true;
                    sendCmd(direction, true).finally(() => { repeatInFlight = false; });
                }, COMMAND_REPEAT_INTERVAL);

                // Set a short timeout to ignore rapid bounces/re-presses
                pressTimeout = setTimeout(() => {
                    // This timeout doesn't make canSendCommand true, 
                    // it just ensures the flag isn't stuck false if release doesn't fire.
                    // We primarily rely on handleRelease to re-enable commands.
                }, DEBOUNCE_PRESS_DELAY); 
            } else {
                    console.log('Press Debounced'); // Log for debugging
            }
        }

        function handleRelease() {
            clearTimeout(pressTimeout);   // Clear any pending press timeout
            clearTimeout(releaseTimeout); // Clear previous refractory timeout
            clearInterval(repeatInterval); // Stop resending the held direction
            repeatInterval = null;

            sendCmd('stop'); // Always send stop immediately on release

            // Start refractory period: Set timeout to re-enable commands
            releaseTimeout = setTimeout(() => {
                canSendCommand = true;
                console.log('Ready for next command'); // Log for debugging
            }, DEBOUNCE_RELEASE_DELAY);
        }

        // --- OTA Function ---
        function startOta() {
            if (confirm('Start Firmware Update? The device will reboot.')) {
                document.getElementById('status').innerText = 'Initiating firmware update...';
                fetch('/ota')
                .then(response => response.text())
                .then(data => {
                    console.log('OTA response:', data);
                    document.getElementById('status').innerText = 'OTA update process started. Device will reboot shortly.';
                })
                .catch(error => {
                    console.error('Error starting OTA:', error);
                    document.getElementById('status').innerText = 'Failed to start OTA update.';
                });
            }
        }

        // --- Reset Function ---
        function resetDevice() {
            console.log("Sending reset command...");
            if (confirm("Are you sure you want to reset the device?")) {
                fetch('/reset')
                    .then(response => response.text())
                    .then(data => {
                        console.log(data);
                        document.body.innerHTML = '<h1>Device is resetting... Please wait. You may need to refresh the page manually.</h1>';
                    })
                    .catch(error => console.error('Error:', error));
            }
        }
            
        // --- WebSocket Functions for Orientation Data ---
        let ws = null;
        let wsReconnectTimeout = null;
        
        // --- Orientation Display Functions ---
        function updateOrientationDisplay(roll, pitch, yaw) {
            // Update numerical values
            document.getElementById('roll-value').textContent = `${roll.toFixed(1)}°`;
            document.getElementById('pitch-value').textContent = `${pitch.toFixed(1)}°`;
            document.getElementById('yaw-value').textContent = `${yaw.toFixed(1)}°`;
            
            // Update roll indicator bar (±180 degrees mapped to ±100% width)
            const rollIndicator = document.getElementById('roll-indicator');
            const rollPercent = Math.max(0, Math.min(100, Math.abs(roll) / 180 * 100));
            rollIndicator.style.width = `${rollPercent}%`;
            rollIndicator.style.backgroundColor = Math.abs(roll) > 45 ? '#ff4444' : 'var(--primary)';
            
            // Update pitch indicator bar (±90 degrees mapped to ±100% width)
            const pitchIndicator = document.getElementById('pitch-indicator');
            const pitchPercent = Math.max(0, Math.min(100, Math.abs(pitch) / 90 * 100));
            pitchIndicator.style.width = `${pitchPercent}%`;
            pitchIndicator.style.backgroundColor = Math.abs(pitch) > 30 ? '#ff4444' : 'var(--primary)';
            
            // Update compass needle (yaw)
            const compassNeedle = document.querySelector('.compass-needle');
            compassNeedle.style.transform = `translateX(-50%) rotate(${yaw}deg)`;
        }
        
        // Seconds as "1h 02m 03s"
        function formatUptime(seconds) {
            if (seconds < 0) return '-';
            const h = Math.floor(seconds / 3600);
            const m = Math.floor((seconds % 3600) / 60);
            const s = seconds % 60;
            const pad = (n) => String(n).padStart(2, '0');
            return h > 0 ? `${h}h ${pad(m)}m ${pad(s)}s` : `${m}m ${pad(s)}s`;
        }

        // STATUS panel: one row per controller, sent by the firmware once per second
        function updateStatusPanel(nodes) {
            const stateText = {
                online: () => '● Online',
                offline: (n) => `● Offline (last seen ${formatUptime(n.age)} ago)`,
                never: () => '● Not seen since boot'
            };
            const tbody = document.getElementById('status-rows');
            tbody.textContent = '';
            nodes.forEach((n) => {
                const row = tbody.insertRow();
                row.insertCell().textContent = n.name;
                const state = row.insertCell();
                state.className = `node-state ${n.state}`;
                state.textContent = stateText[n.state](n);
                row.insertCell().textContent = n.fw || '-';
                row.insertCell().textContent = formatUptime(n.uptime);
                row.insertCell().textContent = n.info || '-';
            });
        }

        // Battery of the UPS module, sent with the STATUS panel data. Current: positive = discharging.
        // Shown to 0.01 V, 0.01 A and 0.1 W: a pragmatic choice, enough for a power budget. The sensor
        // resolves 4 mV and 0.1 mA (1 mA after the shunt swap), but finer digits would only flicker.
        function updateBatteryLine(b) {
            const line = document.getElementById('battery-line');
            if (!b || !b.ok) {
                line.textContent = 'Battery: not readable (UPS sensor not connected or UPS off)';
                return;
            }
            const direction = b.ma < 0 ? 'charging' : 'discharging';
            line.textContent = `Battery: ${(b.mv / 1000).toFixed(2)} V, ${direction} ${(Math.abs(b.ma) / 1000).toFixed(2)} A, ${(Math.abs(b.mw) / 1000).toFixed(1)} W`;
            if (b.limit) {
                const warn = document.createElement('span');
                warn.className = 'limit';
                warn.textContent = ' (at sensor limit: real current is higher)';
                line.appendChild(warn);
            }
        }

        function initWebSocket() {
            const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
            const wsUrl = `${protocol}//${window.location.host}/ws`;
            
            console.log('Connecting to WebSocket:', wsUrl);
            
            ws = new WebSocket(wsUrl);
            
            ws.onopen = function(event) {
                console.log('WebSocket connected');
                updateConnectionStatus(true);
                // Clear any pending reconnection timeout
                if (wsReconnectTimeout) {
                    clearTimeout(wsReconnectTimeout);
                    wsReconnectTimeout = null;
                }
            };
            
            ws.onmessage = function(event) {
                try {
                    const data = JSON.parse(event.data);
                    if (data.type === 'imu_orientation') {
                        updateOrientationDisplay(data.roll, data.pitch, data.yaw);
                    } else if (data.type === 'status') {
                        updateStatusPanel(data.nodes);
                        updateBatteryLine(data.battery);
                    } else if (data.type === 'imu') {
                        // Legacy support for raw IMU data (fallback)
                        console.log('Received legacy raw IMU data - orientation fusion not available');
                    }
                } catch (error) {
                    console.error('Error parsing WebSocket message:', error);
                }
            };
            
            ws.onclose = function(event) {
                console.log('WebSocket disconnected');
                updateConnectionStatus(false);
                // Attempt to reconnect after 3 seconds
                wsReconnectTimeout = setTimeout(() => {
                    console.log('Attempting to reconnect WebSocket...');
                    initWebSocket();
                }, 3000);
            };
            
            ws.onerror = function(error) {
                console.error('WebSocket error:', error);
                updateConnectionStatus(false);
            };
        }
        
        function updateConnectionStatus(connected) {
            const statusElement = document.getElementById('ws-status');
            if (connected) {
                statusElement.textContent = 'WebSocket Connected';
                statusElement.className = 'connection-status connected';
            } else {
                statusElement.textContent = 'WebSocket Disconnected';
                statusElement.className = 'connection-status disconnected';
            }
        }
            
        // --- Status Update Functions ---
        function updateStatus() {
            fetch('/print')
                .then(response => response.text())
                .then(data => {
                    const statusDiv = document.getElementById('status');
                    // Only update if the content has changed to avoid flickering
                    if (statusDiv.innerText !== data) {
                        statusDiv.innerText = data;
                    }
                })
                .catch(error => {
                    // Avoid logging errors too frequently if connection is lost
                    const statusDiv = document.getElementById('status');
                        if (!statusDiv.innerText.startsWith('Error loading status') && !statusDiv.innerText.startsWith('Communication error')) {
                            statusDiv.innerText = 'Error loading status information';
                        }
                });
        }
        
        function startStatusUpdates() {
            updateStatus(); // Initial update
            setInterval(updateStatus, 5000); // Then update every 5 seconds
        }

        // --- Event Listener Setup ---
        // If the page loses focus or is hidden while a button is held, the release event may never
        // arrive and background tabs throttle timers, so stop instead of driving in stutters.
        function releaseIfHeld() {
            if (repeatInterval !== null) {
                console.log('Page lost focus/visibility while driving - stopping');
                handleRelease();
            }
        }
        window.addEventListener('blur', releaseIfHeld);
        document.addEventListener('visibilitychange', () => {
            if (document.hidden) releaseIfHeld();
        });

        window.addEventListener('DOMContentLoaded', (event) => {
            console.log('DOM fully loaded and parsed');
            
            // Add listeners to motor control buttons
            document.querySelectorAll('.motor-btn').forEach(button => {
                const direction = button.getAttribute('data-direction');
                
                // Mouse Events
                button.addEventListener('mousedown', (e) => {
                    if (isTouching) return; // Don't process mouse event if touch is active
                    console.log('mousedown:', direction);
                    handlePress(direction);
                });
                
                // Use mouseleave as a fallback if mouseup occurs outside button
                button.addEventListener('mouseup', (e) => {
                    if (isTouching) return; 
                    console.log('mouseup');
                    handleRelease();
                });
                button.addEventListener('mouseleave', (e) => {
                    if (isTouching) return; 
                    // Check if mouse button is still pressed when leaving
                    if (e.buttons === 1 || e.which === 1) { 
                            console.log('mouseleave while pressed');
                            handleRelease();
                    }
                });

                // Touch Events
                button.addEventListener('touchstart', (e) => {
                    e.preventDefault(); // Important to prevent mouse events
                    isTouching = true;
                    console.log('touchstart:', direction);
                    handlePress(direction);
                });

                button.addEventListener('touchend', (e) => {
                    e.preventDefault(); 
                    console.log('touchend');
                    handleRelease();
                    // Small delay before resetting isTouching flag
                    setTimeout(() => { isTouching = false; }, 100); 
                });
                    button.addEventListener('touchcancel', (e) => {
                    e.preventDefault(); 
                    console.log('touchcancel');
                    handleRelease();
                        setTimeout(() => { isTouching = false; }, 100); 
                });
            });

                // Add listener for the dedicated Stop button
            document.getElementById('btn-stop').addEventListener('click', (e) => {
                    console.log('Stop button clicked');
                    handleRelease(); // Treat click as a release event
            });

            // Add listener for OTA button
                document.getElementById('btn-ota').addEventListener('click', startOta);

            // Initialize WebSocket for orientation data
            initWebSocket();

            // Start status updates
            startStatusUpdates();
        });

    </script>
</body>
</html>
)rawliteral";
    
/*******************************************************************************/
/*                     STATIC FUNCTION DECLARATIONS                            */
/*******************************************************************************/

/*******************************************************************************/
/*                             STATIC VARIABLES                                */
/*******************************************************************************/

/*******************************************************************************/
/*                     GLOBAL FUNCTION DEFINITIONS                             */
/*******************************************************************************/

/*******************************************************************************/
/*                     STATIC FUNCTION DEFINITIONS                             */
/*******************************************************************************/
