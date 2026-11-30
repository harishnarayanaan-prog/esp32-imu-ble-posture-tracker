package com.wearable.posturetracker

import android.Manifest
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.border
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

enum class AppOperatingMode {
    SIMULATION,
    REAL_BLE
}

class MainActivity : ComponentActivity() {

    private lateinit var bleManager: BleManager
    private lateinit var simulationClient: SimulationClient

    private val permissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions()
    ) { permissions ->
        val allGranted = permissions.values.all { it }
        if (allGranted) {
            bleManager.startScan()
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
                        onRequestPermissions = { requestBlePermissions() }
                    )
                }
            }
        }
    }

    private fun requestBlePermissions() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            permissionLauncher.launch(
                arrayOf(
                    Manifest.permission.BLUETOOTH_SCAN,
                    Manifest.permission.BLUETOOTH_CONNECT
                )
            )
        } else {
            permissionLauncher.launch(
                arrayOf(
                    Manifest.permission.ACCESS_FINE_LOCATION,
                    Manifest.permission.BLUETOOTH,
                    Manifest.permission.BLUETOOTH_ADMIN
                )
            )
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
    onRequestPermissions: () -> Unit
) {
    var operatingMode by remember { mutableStateOf(AppOperatingMode.SIMULATION) }
    var selectedTab by remember { mutableStateOf(0) } // 0: Live, 1: Device, 2: Alerts, 3: Settings

    val bleState by bleManager.connectionState.collectAsState()
    val bleTelemetry by bleManager.latestTelemetry.collectAsState()
    val discoveredDevices by bleManager.discoveredDevices.collectAsState()

    val simState by simulationClient.connectionState.collectAsState()
    val simTelemetry by simulationClient.telemetryFlow.collectAsState()
    val simScenario by simulationClient.activeScenario.collectAsState()

    // Determine active telemetry feed according to selected mode
    val activeTelemetry = if (operatingMode == AppOperatingMode.REAL_BLE) bleTelemetry else simTelemetry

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
                            text = if (operatingMode == AppOperatingMode.REAL_BLE) "MODE: REAL BLE DEVICE" else "MODE: SIMULATION (10 Hz)",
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
                    label = { Text("Live Monitor") },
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
                    operatingMode = operatingMode,
                    simState = simState,
                    bleState = bleState,
                    onConnectSim = { simulationClient.connect() },
                    onDisconnectSim = { simulationClient.disconnect() }
                )
                1 -> DeviceConnectionScreen(
                    bleState = bleState,
                    devices = discoveredDevices,
                    onStartScan = onRequestPermissions,
                    onConnect = { addr -> bleManager.connectToDevice(addr) },
                    onDisconnect = { bleManager.disconnect() }
                )
                2 -> AlertHistoryScreen(telemetry = activeTelemetry)
                3 -> SettingsScreen(
                    currentMode = operatingMode,
                    onModeChange = { operatingMode = it },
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
    operatingMode: AppOperatingMode,
    simState: SimulationConnectionState,
    bleState: BleConnectionState,
    onConnectSim: () -> Unit,
    onDisconnectSim: () -> Unit
) {
    LazyColumn(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp)
    ) {
        item {
            // Mode Banner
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
                    Column {
                        Text(
                            text = if (operatingMode == AppOperatingMode.REAL_BLE) "Real BLE Mode" else "Deterministic Simulation Mode",
                            fontWeight = FontWeight.Bold,
                            color = Color.White
                        )
                        Text(
                            text = if (operatingMode == AppOperatingMode.REAL_BLE) {
                                when (bleState) {
                                    is BleConnectionState.Connected -> "Connected: ${(bleState as BleConnectionState.Connected).deviceName}"
                                    is BleConnectionState.Scanning -> "Scanning for ESP32..."
                                    else -> "Disconnected"
                                }
                            } else {
                                when (simState) {
                                    is SimulationConnectionState.Connected -> "Connected: WebSocket ws://10.0.2.2:8000"
                                    is SimulationConnectionState.Connecting -> "Connecting..."
                                    else -> "Disconnected"
                                }
                            },
                            fontSize = 12.sp,
                            color = Color.LightGray
                        )
                    }

                    if (operatingMode == AppOperatingMode.SIMULATION) {
                        Button(
                            onClick = {
                                if (simState is SimulationConnectionState.Connected) onDisconnectSim() else onConnectSim()
                            },
                            colors = ButtonDefaults.buttonColors(
                                containerColor = if (simState is SimulationConnectionState.Connected) Color(0xFFE11D48) else Color(0xFF10B981)
                            )
                        ) {
                            Text(if (simState is SimulationConnectionState.Connected) "Stop" else "Connect")
                        }
                    }
                }
            }
        }

        // Metrics Grid
        item {
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                MetricCard(
                    title = "Posture State",
                    value = telemetry?.postureState?.name ?: "UNKNOWN",
                    subtitle = "Dwell filter: 1500ms",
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
                    value = telemetry?.motionState?.name ?: "STATIONARY",
                    subtitle = "Cadence: ${telemetry?.stepCadenceHz ?: 0.0f} Hz",
                    modifier = Modifier.weight(1f),
                    color = Color(0xFF38BDF8)
                )
            }
        }

        item {
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                MetricCard(
                    title = "Pitch Angle",
                    value = "${telemetry?.pitchDeg ?: 0.0f}°",
                    subtitle = "Thresh: 15.0°",
                    modifier = Modifier.weight(1f)
                )
                MetricCard(
                    title = "Roll Angle",
                    value = "${telemetry?.rollDeg ?: 0.0f}°",
                    subtitle = "Thresh: ±12.0°",
                    modifier = Modifier.weight(1f)
                )
            }
        }

        item {
            Card(
                colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B)),
                shape = RoundedCornerShape(12.dp)
            ) {
                Column(modifier = Modifier.padding(16.dp)) {
                    Text("Biofeedback Actuator State", fontWeight = FontWeight.Bold, color = Color.White)
                    Spacer(modifier = Modifier.height(8.dp))
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween
                    ) {
                        Text("Active Alert: ${telemetry?.alertType?.name ?: "NONE"}", color = Color.LightGray)
                        Text(
                            text = if (telemetry?.motionState == MotionState.WALKING) "Alert Suppressed (Walking)" else "Alert Policy Armed",
                            color = if (telemetry?.motionState == MotionState.WALKING) Color(0xFF10B981) else Color(0xFFF59E0B),
                            fontSize = 12.sp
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
            Text(value, fontSize = 20.sp, fontWeight = FontWeight.Bold, color = color)
            Spacer(modifier = Modifier.height(4.dp))
            Text(subtitle, fontSize = 10.sp, color = Color.DarkGray)
        }
    }
}

@Composable
fun DeviceConnectionScreen(
    bleState: BleConnectionState,
    devices: List<DiscoveredDevice>,
    onStartScan: () -> Unit,
    onConnect: (String) -> Unit,
    onDisconnect: () -> Unit
) {
    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp)
    ) {
        Button(
            onClick = onStartScan,
            modifier = Modifier.fillMaxWidth(),
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF6366F1))
        ) {
            Text(if (bleState is BleConnectionState.Scanning) "Scanning..." else "Scan for ESP32 Posture Tracker")
        }

        Spacer(modifier = Modifier.height(16.dp))

        if (devices.isEmpty()) {
            Box(modifier = Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
                Text(
                    text = "No ESP32 devices found yet.\nEnsure firmware is advertising and Bluetooth is enabled.",
                    color = Color.Gray,
                    fontSize = 13.sp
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
fun AlertHistoryScreen(telemetry: DecodedTelemetry?) {
    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp)
    ) {
        Text("Alert & Actuator History", fontWeight = FontWeight.Bold, fontSize = 16.sp, color = Color.White)
        Spacer(modifier = Modifier.height(12.dp))
        Text(
            text = "Active biofeedback alerts are logged when stationary slouching persists > 1500 ms.",
            fontSize = 12.sp,
            color = Color.LightGray
        )
    }
}

@Composable
fun SettingsScreen(
    currentMode: AppOperatingMode,
    onModeChange: (AppOperatingMode) -> Unit,
    activeScenario: String,
    onScenarioChange: (String) -> Unit
) {
    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(16.dp)
    ) {
        Text("System Settings", fontWeight = FontWeight.Bold, fontSize = 16.sp, color = Color.White)

        Card(colors = CardDefaults.cardColors(containerColor = Color(0xFF1E293B))) {
            Column(modifier = Modifier.padding(16.dp)) {
                Text("Operating Mode", fontWeight = FontWeight.SemiBold, color = Color.White)
                Spacer(modifier = Modifier.height(8.dp))
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Button(
                        onClick = { onModeChange(AppOperatingMode.SIMULATION) },
                        colors = ButtonDefaults.buttonColors(
                            containerColor = if (currentMode == AppOperatingMode.SIMULATION) Color(0xFF6366F1) else Color.DarkGray
                        )
                    ) {
                        Text("Simulation")
                    }
                    Button(
                        onClick = { onModeChange(AppOperatingMode.REAL_BLE) },
                        colors = ButtonDefaults.buttonColors(
                            containerColor = if (currentMode == AppOperatingMode.REAL_BLE) Color(0xFF6366F1) else Color.DarkGray
                        )
                    ) {
                        Text("Real BLE Device")
                    }
                }
            }
        }
    }
}
