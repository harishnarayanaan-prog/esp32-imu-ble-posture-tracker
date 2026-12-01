package com.wearable.posturetracker

import android.Manifest
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import com.wearable.posturetracker.ble.*
import com.wearable.posturetracker.simulation.SimulationClient
import com.wearable.posturetracker.simulation.SimulationConnectionState
import kotlinx.coroutines.delay
import java.util.Locale

enum class AppOperatingMode {
    SIMULATION,
    REAL_BLE
}

data class MobileAlertEntry(
    val timestampMs: Long,
    val alertType: AlertType,
    val postureState: PostureState,
    val isSimulated: Boolean
)

class MainActivity : ComponentActivity() {

    private lateinit var bleManager: BleManager
    private lateinit var simulationClient: SimulationClient

    private val permissionErrorState = mutableStateOf<String?>(null)

    private val permissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions()
    ) { permissions ->
        val allGranted = permissions.values.all { it }
        if (allGranted) {
            permissionErrorState.value = null
            bleManager.startScan()
        } else {
            permissionErrorState.value = "Bluetooth permission denied. Grant Nearby Devices / Location permission in Android Settings."
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        bleManager = BleManager(applicationContext)
        simulationClient = SimulationClient()

        setContent {
            MaterialTheme(
                colorScheme = darkColorScheme(
                    background = Color(0xFF0F172A),
                    surface = Color(0xFF1E293B),
                    primary = Color(0xFF6366F1),
                    secondary = Color(0xFF38BDF8)
                )
            ) {
                Surface(
                    modifier = Modifier.fillMaxSize(),
                    color = MaterialTheme.colorScheme.background
                ) {
                    PostureTrackerApp(
                        bleManager = bleManager,
                        simulationClient = simulationClient,
                        permissionError = permissionErrorState.value,
                        onRequestPermissionsAndScan = { ensurePermissionsAndScan() }
                    )
                }
            }
        }
    }

    private fun requiredBlePermissions(): Array<String> {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            arrayOf(
                Manifest.permission.BLUETOOTH_SCAN,
                Manifest.permission.BLUETOOTH_CONNECT
            )
        } else {
            arrayOf(
                Manifest.permission.ACCESS_FINE_LOCATION,
                Manifest.permission.BLUETOOTH,
                Manifest.permission.BLUETOOTH_ADMIN
            )
        }
    }

    private fun ensurePermissionsAndScan() {
        val perms = requiredBlePermissions()
        val missing = perms.filter {
            ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
        }
        if (missing.isEmpty()) {
            permissionErrorState.value = null
            bleManager.startScan()
        } else {
            permissionLauncher.launch(missing.toTypedArray())
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        bleManager.disconnect()
        simulationClient.disconnect()
    }
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun PostureTrackerApp(
    bleManager: BleManager,
    simulationClient: SimulationClient,
    permissionError: String?,
    onRequestPermissionsAndScan: () -> Unit
) {
    var operatingMode by remember { mutableStateOf(AppOperatingMode.SIMULATION) }
    var selectedTab by remember { mutableStateOf(0) } // 0: Live, 1: Device, 2: Alerts, 3: Settings

    val bleState by bleManager.connectionState.collectAsState()
    val bleTelemetry by bleManager.latestTelemetry.collectAsState()
    val bleStatus by bleManager.latestStatus.collectAsState()
    val discoveredDevices by bleManager.discoveredDevices.collectAsState()

    val simState by simulationClient.connectionState.collectAsState()
    val simTelemetry by simulationClient.telemetryFlow.collectAsState()
    val simScenario by simulationClient.activeScenario.collectAsState()
    val simHost by simulationClient.serverHost.collectAsState()
    val simPort by simulationClient.serverPort.collectAsState()

    val activeTelemetry = if (operatingMode == AppOperatingMode.REAL_BLE) bleTelemetry else simTelemetry

    // Stale telemetry ticker evaluated once per second
    var nowEpochMs by remember { mutableStateOf(System.currentTimeMillis()) }
    LaunchedEffect(Unit) {
        while (true) {
            nowEpochMs = System.currentTimeMillis()
            delay(1000L)
        }
    }
    val isStale = SimulationClient.isTelemetryStale(activeTelemetry, nowEpochMs)

    // Bounded in-memory alert history (max 50 entries)
    val alertHistory = remember { mutableStateListOf<MobileAlertEntry>() }
    LaunchedEffect(activeTelemetry?.sequenceId, activeTelemetry?.alertType, operatingMode) {
        val t = activeTelemetry
        if (t != null && t.alertType != AlertType.NONE) {
            alertHistory.add(
                0,
                MobileAlertEntry(
                    timestampMs = t.timestampMs,
                    alertType = t.alertType,
                    postureState = t.postureState,
                    isSimulated = t.isSimulated
                )
            )
            if (alertHistory.size > 50) {
                alertHistory.removeRange(50, alertHistory.size)
            }
        }
    }

    Scaffold(
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text(
                            text = "Wearable Posture Monitor",
                            fontWeight = FontWeight.Bold,
                            fontSize = 18.sp
                        )
                        Text(
                            text = if (operatingMode == AppOperatingMode.REAL_BLE) {
                                "MODE: REAL BLE DEVICE"
                            } else {
                                "MODE: SIMULATION (SYNTHETIC 10 Hz)"
                            },
                            color = if (operatingMode == AppOperatingMode.REAL_BLE) Color(0xFF38BDF8) else Color(0xFFA855F7),
                            fontSize = 11.sp,
                            fontWeight = FontWeight.SemiBold
                        )
                    }
                },
                colors = TopAppBarDefaults.topAppBarColors(
                    containerColor = Color(0xFF0F172A),
                    titleContentColor = Color.White
                )
            )
        },
        bottomBar = {
            NavigationBar(containerColor = Color(0xFF1E293B)) {
                NavigationBarItem(
                    selected = selectedTab == 0,
                    onClick = { selectedTab = 0 },
                    label = { Text("Live") },
                    icon = {}
                )
                NavigationBarItem(
                    selected = selectedTab == 1,
                    onClick = { selectedTab = 1 },
                    label = { Text("BLE Device") },
                    icon = {}
                )
                NavigationBarItem(
                    selected = selectedTab == 2,
                    onClick = { selectedTab = 2 },
                    label = { Text("Alerts") },
                    icon = {}
                )
                NavigationBarItem(
                    selected = selectedTab == 3,
                    onClick = { selectedTab = 3 },
                    label = { Text("Settings") },
                    icon = {}
                )
            }
        }
    ) { innerPadding ->
        Box(modifier = Modifier.padding(innerPadding)) {
            when (selectedTab) {
                0 -> LiveMonitorScreen(
                    telemetry = activeTelemetry,
                    isStale = isStale,
                    operatingMode = operatingMode,
                    simState = simState,
                    simHost = simHost,
                    simPort = simPort,
                    bleState = bleState,
                    bleStatus = bleStatus,
                    onConnectSim = { simulationClient.connect() },
                    onDisconnectSim = { simulationClient.disconnect() },
                    onReconnectBle = { bleManager.reconnectLastDevice() }
                )
                1 -> DeviceConnectionScreen(
                    bleState = bleState,
                    devices = discoveredDevices,
                    permissionError = permissionError,
                    onStartScan = onRequestPermissionsAndScan,
                    onStopScan = { bleManager.stopScan() },
                    onConnect = { addr ->
                        operatingMode = AppOperatingMode.REAL_BLE
                        bleManager.connectToDevice(addr)
                    },
                    onDisconnect = { bleManager.disconnect() },
                    onReconnect = { bleManager.reconnectLastDevice() }
                )
                2 -> AlertHistoryScreen(alerts = alertHistory)
                3 -> SettingsScreen(
                    currentMode = operatingMode,
                    onModeChange = { newMode -> operatingMode = newMode },
                    simHost = simHost,
                    simPort = simPort,
                    onApplyHostPort = { host, port ->
                        simulationClient.updateHost(host, port, reconnectIfActive = true)
                    },
                    activeScenario = simScenario,
                    onScenarioChange = { simulationClient.setScenario(it) }
                )
            }
        }
    }
}

@Composable
fun LiveMonitorScreen(
    telemetry: DecodedTelemetry?,
    isStale: Boolean,
    operatingMode: AppOperatingMode,
    simState: SimulationConnectionState,
    simHost: String,
    simPort: Int,
    bleState: BleConnectionState,
    bleStatus: DecodedDeviceStatus?,
    onConnectSim: () -> Unit,
    onDisconnectSim: () -> Unit,
    onReconnectBle: () -> Unit
) {
    LazyColumn(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp)
    ) {
        item {
            Card(
                colors = CardDefaults.cardColors(
                    containerColor = if (operatingMode == AppOperatingMode.REAL_BLE) Color(0xFF0C4A6E) else Color(0xFF3B0764)
                ),
                shape = RoundedCornerShape(12.dp)
            ) {
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(14.dp),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    Column(modifier = Modifier.weight(1f)) {
                        Text(
                            text = if (operatingMode == AppOperatingMode.REAL_BLE) "REAL BLE MODE" else "SIMULATION MODE (NOT PHYSICAL HARDWARE)",
                            fontWeight = FontWeight.Bold,
                            fontSize = 13.sp,
                            color = Color.White
                        )
                        Text(
                            text = if (operatingMode == AppOperatingMode.REAL_BLE) {
                                when (bleState) {
                                    is BleConnectionState.Connected -> "Connected: ${bleState.deviceName} (${bleState.deviceAddress})"
                                    is BleConnectionState.Connecting -> "Connecting to ${bleState.deviceAddress}..."
                                    is BleConnectionState.Scanning -> "Scanning for ESP32 GATT server..."
                                    is BleConnectionState.Error -> "BLE Error: ${bleState.message}"
                                    else -> "Disconnected"
                                }
                            } else {
                                when (simState) {
                                    is SimulationConnectionState.Connected -> "Connected: ws://${simState.host}:${simState.port}/ws/telemetry"
                                    is SimulationConnectionState.Connecting -> "Connecting to ws://$simHost:$simPort..."
                                    is SimulationConnectionState.Error -> "WS Error ($simHost:$simPort): ${simState.message}"
                                    else -> "Disconnected (Target: ws://$simHost:$simPort)"
                                }
                            },
                            fontSize = 12.sp,
                            color = Color.LightGray
                        )
                    }

                    Spacer(modifier = Modifier.width(8.dp))

                    if (operatingMode == AppOperatingMode.SIMULATION) {
                        val isSimActive = simState is SimulationConnectionState.Connected ||
                            simState is SimulationConnectionState.Connecting
                        Button(
                            onClick = { if (isSimActive) onDisconnectSim() else onConnectSim() },
                            colors = ButtonDefaults.buttonColors(
                                containerColor = if (isSimActive) Color(0xFFE11D48) else Color(0xFF10B981)
                            )
                        ) {
                            Text(if (isSimActive) "Disconnect" else "Connect")
                        }
                    } else if (bleState is BleConnectionState.Disconnected || bleState is BleConnectionState.Error) {
                        Button(
                            onClick = onReconnectBle,
                            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF38BDF8))
                        ) {
                            Text("Reconnect", color = Color.Black)
                        }
                    }
                }
            }
        }

        if (isStale) {
            item {
                Card(
                    colors = CardDefaults.cardColors(containerColor = Color(0xFF78350F)),
                    shape = RoundedCornerShape(10.dp)
                ) {
                    Text(
                        text = "STALE TELEMETRY WARNING: No packet received in > 3 seconds. Displaying last received values.",
                        modifier = Modifier.padding(12.dp),
                        color = Color(0xFFFDE68A),
                        fontSize = 12.sp,
                        fontWeight = FontWeight.SemiBold
                    )
                }
            }
        }

        item {
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                MetricCard(
                    title = "Posture State",
                    value = telemetry?.postureState?.name ?: "NO DATA",
                    subtitle = if (telemetry?.isSimulated == true) "Simulated (1500ms dwell)" else "BLE GATT (1500ms dwell)",
                    modifier = Modifier.weight(1f),
                    color = when (telemetry?.postureState) {
                        PostureState.NEUTRAL -> Color(0xFF10B981)
                        PostureState.FORWARD_SLOUCH -> Color(0xFFF43F5E)
                        PostureState.LEFT_LEAN, PostureState.RIGHT_LEAN -> Color(0xFFF59E0B)
                        else -> Color.Gray
                    }
                )
                MetricCard(
                    title = "Motion State",
                    value = telemetry?.motionState?.name ?: "--",
                    subtitle = "Cadence: ${String.format(Locale.US, "%.1f", telemetry?.stepCadenceHz ?: 0.0f)} Hz",
                    modifier = Modifier.weight(1f),
                    color = Color(0xFF38BDF8)
                )
            }
        }

        item {
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                MetricCard(
                    title = "Pitch Angle",
                    value = telemetry?.let { String.format(Locale.US, "%.2f°", it.pitchDeg) } ?: "--",
                    subtitle = "Slouch Thresh: 15.0°",
                    modifier = Modifier.weight(1f)
                )
                MetricCard(
                    title = "Roll Angle",
                    value = telemetry?.let { String.format(Locale.US, "%.2f°", it.rollDeg) } ?: "--",
                    subtitle = "Lean Thresh: ±12.0°",
                    modifier = Modifier.weight(1f)
                )
            }
        }

        item {
            Card(
                colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B)),
                shape = RoundedCornerShape(12.dp)
            ) {
                Column(modifier = Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("Biofeedback Actuator & Link Diagnostics", fontWeight = FontWeight.Bold, color = Color.White)
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween
                    ) {
                        Text("Active Alert: ${telemetry?.alertType?.name ?: "NONE"}", color = Color.LightGray, fontSize = 13.sp)
                        Text(
                            text = if (telemetry?.motionState == MotionState.WALKING) "Suppressed (Walking)" else "Armed",
                            color = if (telemetry?.motionState == MotionState.WALKING) Color(0xFF10B981) else Color(0xFFF59E0B),
                            fontSize = 12.sp
                        )
                    }
                    Text(
                        text = "Seq: #${telemetry?.sequenceId ?: 0} | Sensor Valid: ${telemetry?.sensorValid ?: false} | Calib: ${telemetry?.calibrationStatus?.name ?: "UNKNOWN"}",
                        fontSize = 11.sp,
                        color = Color.Gray,
                        fontFamily = FontFamily.Monospace
                    )
                    if (operatingMode == AppOperatingMode.REAL_BLE && bleStatus != null) {
                        Text(
                            text = "Device Status (6B): Ready=${bleStatus.deviceReady}, IMU=${bleStatus.imuConnected}",
                            fontSize = 11.sp,
                            color = Color(0xFF38BDF8),
                            fontFamily = FontFamily.Monospace
                        )
                    }
                }
            }
        }
    }
}

@Composable
fun MetricCard(
    title: String,
    value: String,
    subtitle: String,
    modifier: Modifier = Modifier,
    color: Color = Color.White
) {
    Card(
        modifier = modifier,
        colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B)),
        shape = RoundedCornerShape(12.dp)
    ) {
        Column(modifier = Modifier.padding(14.dp)) {
            Text(title, fontSize = 11.sp, color = Color.Gray, fontWeight = FontWeight.SemiBold)
            Spacer(modifier = Modifier.height(4.dp))
            Text(value, fontSize = 19.sp, fontWeight = FontWeight.Bold, color = color)
            Spacer(modifier = Modifier.height(4.dp))
            Text(subtitle, fontSize = 10.sp, color = Color.LightGray)
        }
    }
}

@Composable
fun DeviceConnectionScreen(
    bleState: BleConnectionState,
    devices: List<DiscoveredDevice>,
    permissionError: String?,
    onStartScan: () -> Unit,
    onStopScan: () -> Unit,
    onConnect: (String) -> Unit,
    onDisconnect: () -> Unit,
    onReconnect: () -> Unit
) {
    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp)
    ) {
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(
                onClick = if (bleState is BleConnectionState.Scanning) onStopScan else onStartScan,
                modifier = Modifier.weight(1f),
                colors = ButtonDefaults.buttonColors(
                    containerColor = if (bleState is BleConnectionState.Scanning) Color(0xFFF59E0B) else Color(0xFF6366F1)
                )
            ) {
                Text(if (bleState is BleConnectionState.Scanning) "Stop Scan" else "Scan ESP32 BLE")
            }

            if (bleState is BleConnectionState.Connected || bleState is BleConnectionState.Connecting) {
                Button(
                    onClick = onDisconnect,
                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFE11D48))
                ) {
                    Text("Disconnect")
                }
            }
        }

        if (permissionError != null) {
            Spacer(modifier = Modifier.height(10.dp))
            Card(colors = CardDefaults.cardColors(containerColor = Color(0xFF7F1D1D))) {
                Text(
                    text = permissionError,
                    color = Color(0xFFFECACA),
                    fontSize = 12.sp,
                    modifier = Modifier.padding(12.dp)
                )
            }
        }

        if (bleState is BleConnectionState.Error) {
            Spacer(modifier = Modifier.height(10.dp))
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically
            ) {
                Text(bleState.message, color = Color(0xFFFDA4AF), fontSize = 12.sp, modifier = Modifier.weight(1f))
                TextButton(onClick = onReconnect) { Text("Retry") }
            }
        }

        Spacer(modifier = Modifier.height(16.dp))

        if (devices.isEmpty()) {
            Box(modifier = Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
                Text(
                    text = "No ESP32-PostureTracker devices found.\nService UUID: ${BleGattAttributes.POSTURE_SERVICE_UUID}",
                    color = Color.Gray,
                    fontSize = 12.sp
                )
            }
        } else {
            LazyColumn(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                items(devices) { device ->
                    Card(
                        colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B)),
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .padding(14.dp),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            Column {
                                Text(device.name, fontWeight = FontWeight.Bold, color = Color.White)
                                Text(device.address, fontSize = 11.sp, color = Color.Gray, fontFamily = FontFamily.Monospace)
                                Text("RSSI: ${device.rssi} dBm", fontSize = 10.sp, color = Color.LightGray)
                            }

                            Button(
                                onClick = { onConnect(device.address) },
                                colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF38BDF8))
                            ) {
                                Text("Connect", color = Color.Black)
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
fun AlertHistoryScreen(alerts: List<MobileAlertEntry>) {
    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp)
    ) {
        Text("Alert & Actuator History (Max 50)", fontWeight = FontWeight.Bold, fontSize = 16.sp, color = Color.White)
        Spacer(modifier = Modifier.height(8.dp))

        if (alerts.isEmpty()) {
            Text(
                text = "No active biofeedback alerts captured yet. Alerts trigger after >1500 ms stationary slouching.",
                fontSize = 12.sp,
                color = Color.LightGray
            )
        } else {
            LazyColumn(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                items(alerts) { entry ->
                    Card(colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B))) {
                        Row(
                            modifier = Modifier.fillMaxWidth().padding(12.dp),
                            horizontalArrangement = Arrangement.SpaceBetween
                        ) {
                            Column {
                                Text(
                                    text = "${entry.alertType.name} — ${entry.postureState.name}",
                                    color = Color(0xFFFDA4AF),
                                    fontWeight = FontWeight.Bold,
                                    fontSize = 13.sp
                                )
                                Text(
                                    text = "Device ts=${entry.timestampMs}ms (${if (entry.isSimulated) "SIMULATION" else "REAL BLE"})",
                                    color = Color.Gray,
                                    fontSize = 11.sp,
                                    fontFamily = FontFamily.Monospace
                                )
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
fun SettingsScreen(
    currentMode: AppOperatingMode,
    onModeChange: (AppOperatingMode) -> Unit,
    simHost: String,
    simPort: Int,
    onApplyHostPort: (String, Int) -> Unit,
    activeScenario: String,
    onScenarioChange: (String) -> Unit
) {
    var hostInput by remember(simHost) { mutableStateOf(simHost) }
    var portInput by remember(simPort) { mutableStateOf(simPort.toString()) }
    var hostError by remember { mutableStateOf<String?>(null) }

    val quickScenarios = listOf(
        "upright_stationary_sitting" to "Upright Stationary",
        "forward_slouch" to "Forward Slouch (Alerts)",
        "walking_while_upright" to "Walking Upright",
        "slouch_while_walking" to "Slouch While Walking (Suppressed)",
        "lateral_left_lean" to "Left Lateral Lean"
    )

    LazyColumn(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(14.dp)
    ) {
        item {
            Text("System Settings", fontWeight = FontWeight.Bold, fontSize = 16.sp, color = Color.White)
        }

        item {
            Card(colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B))) {
                Column(modifier = Modifier.padding(16.dp)) {
                    Text("Telemetry Data Source", fontWeight = FontWeight.SemiBold, color = Color.White)
                    Spacer(modifier = Modifier.height(8.dp))
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(
                            onClick = { onModeChange(AppOperatingMode.SIMULATION) },
                            colors = ButtonDefaults.buttonColors(
                                containerColor = if (currentMode == AppOperatingMode.SIMULATION) Color(0xFF6366F1) else Color.DarkGray
                            )
                        ) { Text("Simulation") }

                        Button(
                            onClick = { onModeChange(AppOperatingMode.REAL_BLE) },
                            colors = ButtonDefaults.buttonColors(
                                containerColor = if (currentMode == AppOperatingMode.REAL_BLE) Color(0xFF38BDF8) else Color.DarkGray
                            )
                        ) { Text("Real BLE Device") }
                    }
                }
            }
        }

        item {
            Card(colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B))) {
                Column(modifier = Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text("Simulation Backend Host (Emulator or LAN IP)", fontWeight = FontWeight.SemiBold, color = Color.White)
                    Text(
                        text = "Use 10.0.2.2 for Android Emulator, or your PC's Wi-Fi IPv4 (e.g. 192.168.1.42) for physical Android phones.",
                        fontSize = 11.sp,
                        color = Color.LightGray
                    )
                    OutlinedTextField(
                        value = hostInput,
                        onValueChange = { hostInput = it },
                        label = { Text("Host / LAN IP") },
                        singleLine = true,
                        modifier = Modifier.fillMaxWidth()
                    )
                    OutlinedTextField(
                        value = portInput,
                        onValueChange = { portInput = it },
                        label = { Text("Port (default 8000)") },
                        singleLine = true,
                        modifier = Modifier.fillMaxWidth()
                    )
                    if (hostError != null) {
                        Text(hostError!!, color = Color(0xFFFDA4AF), fontSize = 12.sp)
                    }
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        TextButton(onClick = { hostInput = SimulationClient.DEFAULT_EMULATOR_HOST; portInput = "8000" }) {
                            Text("Emulator (10.0.2.2)")
                        }
                        Button(
                            onClick = {
                                val parsedPort = portInput.trim().toIntOrNull()
                                if (hostInput.isBlank() || parsedPort == null || parsedPort !in 1..65535) {
                                    hostError = "Enter a valid host and port (1-65535)."
                                } else {
                                    hostError = null
                                    onApplyHostPort(hostInput.trim(), parsedPort)
                                }
                            }
                        ) {
                            Text("Apply Host")
                        }
                    }
                }
            }
        }

        item {
            Card(colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B))) {
                Column(modifier = Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("Simulation Scenario", fontWeight = FontWeight.SemiBold, color = Color.White)
                    quickScenarios.forEach { (id, label) ->
                        Button(
                            onClick = { onScenarioChange(id) },
                            modifier = Modifier.fillMaxWidth(),
                            colors = ButtonDefaults.buttonColors(
                                containerColor = if (activeScenario == id) Color(0xFF6366F1) else Color(0xFF0F172A)
                            )
                        ) {
                            Text(label)
                        }
                    }
                }
            }
        }
    }
}
