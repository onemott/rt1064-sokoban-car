package com.example.remote_wifi

import android.Manifest
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.net.wifi.ScanResult
import android.net.wifi.WifiManager
import android.os.Bundle
import android.util.Log
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.animation.core.animateOffsetAsState
import androidx.compose.animation.core.tween
import androidx.compose.animation.core.snap
import androidx.compose.animation.core.Animatable
import androidx.compose.animation.core.VectorConverter
import androidx.compose.animation.AnimatedVisibility
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.LazyListState
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.zIndex
import androidx.compose.ui.draw.scale
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.PointerInputScope
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.ui.platform.LocalConfiguration
import android.os.Handler
import android.os.Looper
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.text.PlatformTextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.unit.sp
import androidx.compose.ui.graphics.toArgb
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.coroutines.delay
import com.example.remote_wifi.ui.theme.RemoteWifiTheme
import com.example.remote_wifi.HotspotDeviceScanner
import kotlin.math.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.Refresh
import kotlin.math.cos
import kotlin.math.sin

/**
 * 主活动类 - 实现小车控制UI和逻辑
 */
class MainActivity : ComponentActivity() {
    private val TAG = "MainActivity"
    private lateinit var wifiManager: WifiManager
    private val REQUEST_LOCATION_PERMISSION = 1
    
    // 添加一个全局的scannedDevices状态，用于存储扫描结果
    var scannedDevices = listOf<WifiDevice>()
        set(value) {
            field = value
            // 更新Compose UI中的状态
            scannedDevicesState.value = value
        }
    
    // 添加一个MutableState来在Compose中使用
    val scannedDevicesState = mutableStateOf(listOf<WifiDevice>())
    
    private val wifiScanReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            val success = intent.getBooleanExtra(WifiManager.EXTRA_RESULTS_UPDATED, false)
            if (success) {
                scanSuccess()
            } else {
                // 扫描失败，使用过时的扫描结果
                scanFailure()
            }
        }
    }
    
    private fun scanSuccess() {
        try {
            val results = wifiManager.scanResults
            // 过滤出小车设备（基于名称或MAC地址），排除手机热点
            val carDevices = results.filter { result ->
                // 检查是否符合小车设备特征
                val isCarDevice = result.SSID.contains("SEEK", ignoreCase = true) || 
                                 result.SSID.contains("WIFI", ignoreCase = true) ||
                                 result.BSSID?.contains("10:91:a8", ignoreCase = true) ?: false
                
                // 排除典型的手机热点命名
                val isHotspot = result.SSID.contains("AndroidAP", ignoreCase = true) ||
                               result.SSID.contains("iPhone", ignoreCase = true) ||
                               result.SSID.contains("iPad", ignoreCase = true) ||
                               result.SSID.contains("Samsung", ignoreCase = true) ||
                               result.SSID.contains("Galaxy", ignoreCase = true) ||
                               result.SSID.contains("HUAWEI", ignoreCase = true) ||
                               result.SSID.contains("Honor", ignoreCase = true) ||
                               result.SSID.contains("OPPO", ignoreCase = true) ||
                               result.SSID.contains("vivo", ignoreCase = true) ||
                               result.SSID.contains("Xiaomi", ignoreCase = true) ||
                               result.SSID.contains("Redmi", ignoreCase = true) ||
                // 检查是否是移动热点的典型特征
                               result.SSID.matches(Regex("^[A-Za-z]{4,8}[0-9]{3,4}$")) ||  // 例如: John123, Phone4567
                               result.SSID.matches(Regex("^[A-Za-z]+\\s[A-Za-z]+$")) ||   // 例如: John Phone
                               result.SSID.contains("Hotspot", ignoreCase = true) ||
                               result.SSID.contains("热点", ignoreCase = true) ||
                               result.SSID.contains("Mobile", ignoreCase = true) ||
                               result.SSID.contains("Tether", ignoreCase = true) ||
                               result.SSID.contains("Share", ignoreCase = true)
                
                // 是小车设备且不是热点
                isCarDevice && !isHotspot
            }.map { result ->
                // 尝试从当前连接的WiFi网络信息推导可能的小车IP地址
                val potentialIp = getPotentialCarIp(this)
                WifiDevice(result.SSID, result.BSSID ?: "", potentialIp)
            }
            
            // 检查是否已连接到WiFi网络
            val connectionInfo = wifiManager.connectionInfo
            val isConnected = connectionInfo != null && connectionInfo.networkId != -1
            
            // 如果没有找到符合条件的小车设备，但用户已经连接了WiFi网络，
            // 则添加一个基于当前连接信息推导的小车设备
            if (carDevices.isEmpty() && isConnected) {
                // 使用当前连接的WiFi信息创建一个虚拟的小车设备
                val carIp = getPotentialCarIp(this)
                val ssid = connectionInfo.ssid.replace("\"", "")
                val bssid = connectionInfo.bssid ?: ""
                val virtualDevice = WifiDevice(ssid, bssid, carIp)
                scannedDevices = listOf(virtualDevice)
            } else {
                scannedDevices = carDevices
                
                // 即使找到了设备，如果用户已连接WiFi网络，也添加当前连接的设备
                if (isConnected) {
                    val carIp = getPotentialCarIp(this)
                    val ssid = connectionInfo.ssid.replace("\"", "")
                    val bssid = connectionInfo.bssid ?: ""
                    val currentDevice = WifiDevice(ssid, bssid, carIp)
                    
                    // 检查是否已经在列表中
                    if (!scannedDevices.any { it.ssid == currentDevice.ssid && it.mac == currentDevice.mac }) {
                        scannedDevices = scannedDevices + currentDevice
                    }
                }
            }
            
            Log.d(TAG, "找到 ${scannedDevices.size} 个可能的小车设备")
        } catch (e: Exception) {
            Log.e(TAG, "扫描成功但处理结果时出错", e)
        }
    }
    
    private fun scanFailure() {
        try {
            val results = wifiManager.scanResults
            // 使用与scanSuccess相同的方式处理结果
            // 过滤出小车设备（基于名称或MAC地址），排除手机热点
            val carDevices = results.filter { result ->
                // 检查是否符合小车设备特征
                val isCarDevice = result.SSID.contains("SEEK", ignoreCase = true) || 
                                 result.SSID.contains("WIFI", ignoreCase = true) ||
                                 result.BSSID?.contains("10:91:a8", ignoreCase = true) ?: false
                
                // 排除典型的手机热点命名
                val isHotspot = result.SSID.contains("AndroidAP", ignoreCase = true) ||
                               result.SSID.contains("iPhone", ignoreCase = true) ||
                               result.SSID.contains("iPad", ignoreCase = true) ||
                               result.SSID.contains("Samsung", ignoreCase = true) ||
                               result.SSID.contains("Galaxy", ignoreCase = true) ||
                               result.SSID.contains("HUAWEI", ignoreCase = true) ||
                               result.SSID.contains("Honor", ignoreCase = true) ||
                               result.SSID.contains("OPPO", ignoreCase = true) ||
                               result.SSID.contains("vivo", ignoreCase = true) ||
                               result.SSID.contains("Xiaomi", ignoreCase = true) ||
                               result.SSID.contains("Redmi", ignoreCase = true) ||
                // 检查是否是移动热点的典型特征
                               result.SSID.matches(Regex("^[A-Za-z]{4,8}[0-9]{3,4}$")) ||  // 例如: John123, Phone4567
                               result.SSID.matches(Regex("^[A-Za-z]+\\s[A-Za-z]+$")) ||   // 例如: John Phone
                               result.SSID.contains("Hotspot", ignoreCase = true) ||
                               result.SSID.contains("热点", ignoreCase = true) ||
                               result.SSID.contains("Mobile", ignoreCase = true) ||
                               result.SSID.contains("Tether", ignoreCase = true) ||
                               result.SSID.contains("Share", ignoreCase = true)
                
                // 是小车设备且不是热点
                isCarDevice && !isHotspot
            }.map { result ->
                // 尝试从当前连接的WiFi网络信息推导可能的小车IP地址
                val potentialIp = getPotentialCarIp(this)
                WifiDevice(result.SSID, result.BSSID ?: "", potentialIp)
            }
            
            // 检查是否已连接到WiFi网络
            val connectionInfo = wifiManager.connectionInfo
            val isConnected = connectionInfo != null && connectionInfo.networkId != -1
            
            // 如果没有找到符合条件的小车设备，但用户已经连接了WiFi网络，
            // 则添加一个基于当前连接信息推导的小车设备
            if (carDevices.isEmpty() && isConnected) {
                // 使用当前连接的WiFi信息创建一个虚拟的小车设备
                val carIp = getPotentialCarIp(this)
                val ssid = connectionInfo.ssid.replace("\"", "")
                val bssid = connectionInfo.bssid ?: ""
                val virtualDevice = WifiDevice(ssid, bssid, carIp)
                scannedDevices = listOf(virtualDevice)
            } else {
                scannedDevices = carDevices
                
                // 即使找到了设备，如果用户已连接WiFi网络，也添加当前连接的设备
                if (isConnected) {
                    val carIp = getPotentialCarIp(this)
                    val ssid = connectionInfo.ssid.replace("\"", "")
                    val bssid = connectionInfo.bssid ?: ""
                    val currentDevice = WifiDevice(ssid, bssid, carIp)
                    
                    // 检查是否已经在列表中
                    if (!scannedDevices.any { it.ssid == currentDevice.ssid && it.mac == currentDevice.mac }) {
                        scannedDevices = scannedDevices + currentDevice
                    }
                }
            }
            
            Log.d(TAG, "扫描失败，使用缓存结果: ${scannedDevices.size}")
        } catch (e: Exception) {
            Log.e(TAG, "处理扫描失败结果时出错", e)
        }
    }

    private fun loadSettings() {
        try {
            val sharedPref = getSharedPreferences("AppPrefs", Context.MODE_PRIVATE)
            val savedCarIp = sharedPref.getString("CAR_IP", "192.168.43.100") ?: "192.168.43.100"
            val savedCarPort = sharedPref.getInt("CAR_PORT", 6666)
            val savedLocalIp = sharedPref.getString("LOCAL_IP", "") ?: ""
            val savedLocalPort = sharedPref.getInt("LOCAL_PORT", 8087)

            UdpCarController.updateCarIpAndPort(savedCarIp, savedCarPort)
            UdpCarController.updateLocalConfig(savedLocalPort, savedLocalIp)
            Log.d(TAG, "Loaded settings: Car=$savedCarIp:$savedCarPort, Local=$savedLocalIp:$savedLocalPort")
        } catch (e: Exception) {
            Log.e(TAG, "Error loading settings", e)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        
        // Enable immersive mode (hide system bars)
        val windowInsetsController = WindowCompat.getInsetsController(window, window.decorView)
        windowInsetsController.systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        windowInsetsController.hide(WindowInsetsCompat.Type.systemBars())
        
        // 加载保存的设置
        loadSettings()
        
        try {
            // 初始化WiFi管理器
            wifiManager = applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
            
            // 注册WiFi扫描结果接收器
            val intentFilter = IntentFilter()
            intentFilter.addAction(WifiManager.SCAN_RESULTS_AVAILABLE_ACTION)
            registerReceiver(wifiScanReceiver, intentFilter)
        } catch (e: Exception) {
            Log.e(TAG, "初始化WiFi管理器时出错", e)
        }
        
        try {
            // 初始化UDP控制器
            UdpCarController.initialize()
            UdpCarController.startReceiving()
        } catch (e: Exception) {
            Log.e(TAG, "初始化UDP控制器时出错", e)
        }
        
        setContent {
            RemoteWifiTheme {
                Surface(modifier = Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
                    MainScreen(context = this@MainActivity)
                }
            }
        }
        
        // 检查位置权限（Android 10+需要位置权限才能扫描WiFi）
        checkLocationPermission()
    }
    
    private fun checkLocationPermission() {
        try {
            if (ContextCompat.checkSelfPermission(
                    this,
                    Manifest.permission.ACCESS_FINE_LOCATION
                ) != PackageManager.PERMISSION_GRANTED
            ) {
                ActivityCompat.requestPermissions(
                    this,
                    arrayOf(Manifest.permission.ACCESS_FINE_LOCATION),
                    REQUEST_LOCATION_PERMISSION
                )
            } else {
                // 已有权限，可以开始扫描
                startWifiScan()
            }
        } catch (e: Exception) {
            Log.e(TAG, "检查位置权限时出错", e)
        }
    }
    
    private fun startWifiScan() {
        try {
            val success = wifiManager.startScan()
            if (!success) {
                // 扫描失败处理
                scanFailure()
            }
        } catch (e: Exception) {
            Log.e(TAG, "启动WiFi扫描时出错", e)
        }
    }
    
    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<String>,
        grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        when (requestCode) {
            REQUEST_LOCATION_PERMISSION -> {
                if ((grantResults.isNotEmpty() && grantResults[0] == PackageManager.PERMISSION_GRANTED)) {
                    startWifiScan()
                } else {
                    Toast.makeText(this, "需要位置权限才能扫描WiFi设备", Toast.LENGTH_SHORT).show()
                }
                return
            }
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        try {
            UdpCarController.close()
        } catch (e: Exception) {
            Log.e(TAG, "关闭UDP控制器时出错", e)
        }
        
        try {
            unregisterReceiver(wifiScanReceiver)
        } catch (e: Exception) {
            Log.e(TAG, "注销WiFi扫描接收器时出错", e)
        }
    }
}

@Composable
fun MainScreen(context: Context) {
    // Helper function to get local IP address
    fun getLocalDeviceIp(context: Context): String? {
        try {
            val wifiManager = context.applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
            val wifiInfo = wifiManager.connectionInfo
            val ipAddress = wifiInfo.ipAddress
            if (ipAddress != 0) {
                return String.format(
                    "%d.%d.%d.%d",
                    (ipAddress and 0xff),
                    (ipAddress shr 8 and 0xff),
                    (ipAddress shr 16 and 0xff),
                    (ipAddress shr 24 and 0xff)
                )
            }
        } catch (e: Exception) {
            Log.e("MainActivity", "Error getting local IP", e)
        }
        return null
    }

    var carIp by remember { mutableStateOf(UdpCarController.getCarIp()) }
    var carPort by remember { mutableStateOf(UdpCarController.getCarPort().toString()) }
    var localIp by remember { 
        mutableStateOf(
            // Try to get actual device IP first, fallback to stored bind IP, then default prefix
            getLocalDeviceIp(context) ?: 
            UdpCarController.getLocalIpBind()?.takeIf { it.isNotEmpty() } ?: 
            "192.168."
        ) 
    }
    var localPort by remember { mutableStateOf(UdpCarController.getLocalPort().toString()) }
    
    // Track connection state for UI updates
    var isConnected by remember { mutableStateOf(UdpCarController.isConnected()) }
    
    // Subscribe to connection state changes
    DisposableEffect(Unit) {
        UdpCarController.setOnConnectionStateListener { connected ->
            isConnected = connected
        }
        onDispose { }
    }
    
    var connectedIp by remember { mutableStateOf(UdpCarController.getCarIp()) }
    
    Scaffold(
        // FAB removed to avoid overlap
    ) { paddingValues ->
        Box(
            modifier = Modifier
                .fillMaxSize()
                .background(MaterialTheme.colorScheme.background)
                .padding(paddingValues)
        ) {
            // 背景文字
            if (!isConnected) {
                Text(
                    text = "弹指之间",
                    style = MaterialTheme.typography.headlineMedium,
                    color = MaterialTheme.colorScheme.onBackground.copy(alpha = 0.3f),
                    modifier = Modifier
                        .align(Alignment.Center)
                        .padding(bottom = 100.dp)
                )
            }
            
            Column(modifier = Modifier.fillMaxSize(), horizontalAlignment = Alignment.CenterHorizontally) {
                // Connection Settings Card - Only show when NOT connected
                if (!isConnected) {
                    Spacer(modifier = Modifier.height(20.dp))
                    // Title
                    Text(
                        text = "21届全国大学生智能汽车竞赛智能视觉组调试神器",
                        style = MaterialTheme.typography.titleMedium,
                        fontWeight = androidx.compose.ui.text.font.FontWeight.Bold,
                        modifier = Modifier.padding(bottom = 8.dp)
                    )
                    Card(
                        modifier = Modifier.fillMaxWidth().padding(16.dp),
                        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceVariant)
                    ) {
                        Column(modifier = Modifier.padding(16.dp)) {
                            Text("连接设置", style = MaterialTheme.typography.titleMedium, modifier = Modifier.padding(bottom = 8.dp))
                            
                            // Car Settings
                            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                                OutlinedTextField(
                                    value = carIp,
                                    onValueChange = { newIp -> 
                                        carIp = newIp
                                        // Sync Phone IP prefix (User request: keep synced except last part)
                                        val parts = newIp.split(".")
                                        if (parts.size >= 3) {
                                            // Reconstruct prefix: "192.168.1."
                                            val prefix = parts.take(3).joinToString(".") + "."
                                            
                                            // Check if localIp currently has a valid format to preserve the last part
                                            if (localIp.count { it == '.' } >= 3) {
                                                 val localParts = localIp.split(".")
                                                 // If localParts has enough parts, take the last one
                                                 if (localParts.isNotEmpty()) {
                                                     val lastPart = localParts.last()
                                                     // Update localIp with new prefix + old last part
                                                     localIp = prefix + lastPart
                                                 } else {
                                                     localIp = prefix
                                                 }
                                            } else {
                                                // If localIp was incomplete, just set prefix
                                                localIp = prefix
                                            }
                                        }
                                    },
                                    label = { Text("小车 IP (默认192.168..)") },
                                    modifier = Modifier.weight(2f)
                                )
                                OutlinedTextField(
                                    value = carPort,
                                    onValueChange = { carPort = it },
                                    label = { Text("端口 (6666)") },
                                    modifier = Modifier.weight(1f)
                                )
                            }
                            
                            Spacer(modifier = Modifier.height(8.dp))
                            
                            // Phone Settings
                            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                                OutlinedTextField(
                                    value = localIp,
                                    onValueChange = { localIp = it },
                                    label = { Text("手机 IP (本机)") },
                                    modifier = Modifier.weight(2f)
                                )
                                OutlinedTextField(
                                    value = localPort,
                                    onValueChange = { localPort = it },
                                    label = { Text("端口 (8087)") },
                                    modifier = Modifier.weight(1f)
                                )
                            }
                            
                            Spacer(modifier = Modifier.height(16.dp))
                            
                            Button(
                                onClick = {
                                    val cPort = carPort.toIntOrNull() ?: 6666
                                    val lPort = localPort.toIntOrNull() ?: 8087
                                    
                                    // 保存设置到本地
                                    val sharedPref = context.getSharedPreferences("AppPrefs", Context.MODE_PRIVATE)
                                    with (sharedPref.edit()) {
                                        putString("CAR_IP", carIp)
                                        putInt("CAR_PORT", cPort)
                                        putString("LOCAL_IP", localIp)
                                        putInt("LOCAL_PORT", lPort)
                                        apply()
                                    }
                                    
                                    UdpCarController.updateCarIpAndPort(carIp, cPort)
                                    // 传递localIp，UdpCarController会处理不完整的IP
                                    UdpCarController.updateLocalConfig(lPort, localIp)
                                    
                                    // Re-initialize connection
                                    val initSuccess = UdpCarController.initialize()
                                    
                                    if (initSuccess) {
                                        UdpCarController.startReceiving()
                                        
                                        // Test connection
                                        CoroutineScope(Dispatchers.IO).launch {
                                            val testConnection = UdpCarController.testConnection()
                                            withContext(Dispatchers.Main) {
                                                if (testConnection) {
                                                    UdpCarController.setConnected(true)
                                                    connectedIp = carIp
                                                    Toast.makeText(context, "连接成功", Toast.LENGTH_SHORT).show()
                                                } else {
                                                    Toast.makeText(context, "连接测试失败，但UDP服务已启动", Toast.LENGTH_SHORT).show()
                                                    UdpCarController.setConnected(true) 
                                                }
                                            }
                                        }
                                    } else {
                                        Toast.makeText(context, "UDP初始化失败，请检查IP地址是否为本机有效IP", Toast.LENGTH_LONG).show()
                                        UdpCarController.setConnected(false)
                                    }
                                },
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Text("应用设置并连接")
                            }
                        }
                    }
                }
                
                // Control Screen
                if (isConnected) {
                    CarControllerScreen(
                        onDisconnect = {
                            UdpCarController.setConnected(false)
                            UdpCarController.close()
                        }
                    )
                }
            }
            
            // Developer Info - Auto hide after 5 seconds
            // Only show when NOT connected (on settings screen)
            if (!isConnected) {
                var showDevInfo by remember { mutableStateOf(true) }
                LaunchedEffect(Unit) {
                    delay(5000)
                    showDevInfo = false
                }
                
                AnimatedVisibility(
                    visible = showDevInfo,
                    enter = fadeIn(),
                    exit = fadeOut(),
                    modifier = Modifier.align(Alignment.BottomCenter).padding(bottom = 16.dp)
                ) {
                    Text(
                        text = "由SCCIPC弹指之间开发",
                        style = MaterialTheme.typography.bodySmall,
                        color = Color.Gray
                    )
                }
            }
        }
    }
}

// WiFi设备数据类
data class WifiDevice(val ssid: String, val mac: String, val ip: String)

@Composable
fun DeviceSelectionDialog(
    devices: List<WifiDevice>,
    onSelectDevice: (WifiDevice) -> Unit,
    onDismiss: () -> Unit
) {
    Box(modifier = Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
        Surface(
            modifier = Modifier
                .fillMaxSize()
                .background(Color.Black.copy(alpha = 0.5f))
                .clickable { onDismiss() },
            color = Color.Transparent
        ) {}
        
        Surface(
            modifier = Modifier
                .fillMaxWidth(0.8f)
                .padding(20.dp)
                .clickable { /* 防止点击对话框内容关闭对话框 */ },
            shape = RoundedCornerShape(16.dp)
        ) {
            Column(modifier = Modifier.padding(16.dp)) {
                Text(text = "选择设备", style = MaterialTheme.typography.headlineMedium)
                Spacer(modifier = Modifier.height(16.dp))
                
                if (devices.isEmpty()) {
                    Text(text = "未找到可用的设备")
                } else {
                    LazyColumn {
                        items(devices) {
                            DeviceItem(device = it, onClick = { onSelectDevice(it) })
                        }
                    }
                }
                
                Spacer(modifier = Modifier.height(16.dp))
                Button(
                    onClick = { onDismiss() },
                    modifier = Modifier.fillMaxWidth()
                ) {
                    Text(text = "关闭")
                }
            }
        }
    }
}

@Composable
fun DeviceItem(device: WifiDevice, onClick: () -> Unit) {
    Surface(
        modifier = Modifier
            .fillMaxWidth()
            .padding(8.dp)
            .clickable { onClick() },
        shape = RoundedCornerShape(8.dp),
        color = MaterialTheme.colorScheme.primaryContainer
    ) {
        Column(modifier = Modifier.padding(12.dp)) {
            Text(text = device.ssid, style = MaterialTheme.typography.titleMedium)
            Text(text = "MAC地址: ${device.mac}", style = MaterialTheme.typography.bodySmall)
            Text(text = "推荐IP地址: ${device.ip}", style = MaterialTheme.typography.bodyLarge)
        }
    }
}

/**
 * 从WiFi连接信息中推导小车IP地址
 * 小车通常使用固定的IP地址模式，如网关地址或特定网段
 */
private fun getPotentialCarIp(context: Context): String {
    val wifiManager = context.getSystemService(Context.WIFI_SERVICE) as WifiManager
    val dhcpInfo = wifiManager.dhcpInfo
    
    if (dhcpInfo.gateway != 0) {
        // 转换网关IP为字符串格式
        val gatewayIp = String.format("%d.%d.%d.%d",
            (dhcpInfo.gateway and 0xFF),
            (dhcpInfo.gateway shr 8 and 0xFF),
            (dhcpInfo.gateway shr 16 and 0xFF),
            (dhcpInfo.gateway shr 24 and 0xFF))
        
        // 如果网关是192.168.43.1，小车可能是192.168.43.100
        if (gatewayIp.startsWith("192.168.43.")) {
            return "192.168.43.100"
        }
        // 如果网关是192.168.8.x，小车可能是192.168.8.165
        else if (gatewayIp.startsWith("192.168.8.")) {
            return "192.168.8.165"
        }
        // 其他情况下，假设小车IP是网关地址最后一段改为1
        else {
            val parts = gatewayIp.split(".")
            if (parts.size == 4) {
                return "${parts[0]}.${parts[1]}.${parts[2]}.1"
            }
        }
    }
    
    // 默认IP地址
    return "192.168.43.100"
}

/**
 * 从当前WiFi连接中获取小车的实际IP地址
 * 优先从连接信息推导，如果无法推导则使用备选方案
 */
private fun getCarIpFromConnection(context: Context): String {
    // 方案1：尝试从小车设备获取IP（如果设备支持）
    val wifiManager = context.getSystemService(Context.WIFI_SERVICE) as WifiManager
    val connectionInfo = wifiManager.connectionInfo
    
    if (connectionInfo != null && connectionInfo.networkId != -1) {
        // 获取当前网络的网关信息
        val dhcpInfo = wifiManager.dhcpInfo
        
        // 根据不同的WiFi网络返回对应的小车IP地址
        if (dhcpInfo != null) {
            val gatewayIp = String.format("%d.%d.%d.%d",
                (dhcpInfo.gateway and 0xFF),
                (dhcpInfo.gateway shr 8 and 0xFF),
                (dhcpInfo.gateway shr 16 and 0xFF),
                (dhcpInfo.gateway shr 24 and 0xFF))
            
            // 根据常见的小车IP地址模式返回对应的地址
            when {
                gatewayIp.startsWith("192.168.43.") -> return "192.168.43.100"
                gatewayIp.startsWith("192.168.8.") -> return "192.168.8.165"
                gatewayIp.startsWith("192.168.1.") -> return "192.168.1.1"
                gatewayIp.startsWith("192.168.0.") -> return "192.168.0.1"
                else -> {
                    // 对于其他网络，尝试使用网关地址或常见的小车IP地址
                    val parts = gatewayIp.split(".")
                    if (parts.size == 4) {
                        return "${parts[0]}.${parts[1]}.${parts[2]}.1"
                    }
                }
            }
        }
    }
    
    // 如果无法从连接信息中推导，返回默认IP地址
    return getPotentialCarIp(context)
}

@Composable
fun PIDSlider(
    label: String,
    value: Float,
    onValueChange: (Float) -> Unit
) {
    Column(modifier = Modifier.fillMaxWidth().padding(vertical = 0.dp)) {
        Row(
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween,
            modifier = Modifier.fillMaxWidth()
        ) {
            Text(text = "$label: ${String.format("%.2f", value)}", style = MaterialTheme.typography.bodySmall, fontSize = 10.sp)
            Row {
                Button(
                    onClick = { onValueChange((value - 0.01f).coerceIn(-100f, 100f)) },
                    contentPadding = PaddingValues(0.dp),
                    modifier = Modifier.size(18.dp),
                    shape = RoundedCornerShape(4.dp)
                ) { Text("-", fontSize = 9.sp) }
                Spacer(modifier = Modifier.width(4.dp))
                Button(
                    onClick = { onValueChange((value + 0.01f).coerceIn(-100f, 100f)) },
                    contentPadding = PaddingValues(0.dp),
                    modifier = Modifier.size(18.dp),
                    shape = RoundedCornerShape(4.dp)
                ) { Text("+", fontSize = 9.sp) }
            }
        }
        Slider(
            value = value,
            onValueChange = onValueChange,
            valueRange = -100f..100f,
            modifier = Modifier.height(16.dp)
        )
    }
}

@Composable
fun CarControllerScreen(onDisconnect: () -> Unit) {
    val messages = remember { mutableStateListOf<String>() }
    // Use a map to store text by location to avoid overwriting issues
    val ipsTexts = remember { mutableStateMapOf<String, IpsText>() }
    var inputMessage by remember { mutableStateOf("") }
    var connectionInfo by remember { mutableStateOf(UdpCarController.getConnectionInfo()) }
    var mapLines by remember { mutableStateOf<List<String>>(emptyList()) }
    var showLogPage by remember { mutableStateOf(false) }
    var carPoint by remember { mutableStateOf<FloatPoint?>(null) }
    var carVec by remember { mutableStateOf<Pair<Float, Float>?>(null) }
    var lastCarRaw by remember { mutableStateOf("") } // Debug info
    
    // Global Position Mode State
    var useGlobalPosition by remember { mutableStateOf(false) }
    // Initialize car at Grid(5, 1) by default for testing positioning without map data
    var globalCarPoint by remember { mutableStateOf(FloatPoint(5f, 1f)) } 
    var globalCarVec by remember { mutableStateOf(0f to 0f) } // Default vec
    
    // State for Relative Positioning
    var startMcuPos by remember { mutableStateOf<Pair<Float, Float>?>(null) }
    // Initialize start grid at (5, 1) as well
    var startCarGrid by remember { mutableStateOf<GridPoint?>(GridPoint(5, 1)) }
    var lastMcuPos by remember { mutableStateOf(0f to 0f) } // Track latest MCU pos regardless of mode

    
    // PID State
    var pidP by remember { mutableStateOf(25.39f) }
    var pidI by remember { mutableStateOf(5.503f) }
    var pidD by remember { mutableStateOf(0.0f) }
    var isPidEnabled by remember { mutableStateOf(false) }
    
    // Request ID State
    var hasUnreadRequest by remember { mutableStateOf(false) }

    fun sendPid() {
        if (isPidEnabled) {
            val command = String.format(java.util.Locale.US, "#PID#%.2f,%.2f,%.2f", pidP, pidI, pidD)
            UdpCarController.sendCommand(command)
        }
    }

    val listState = rememberLazyListState()
    
    LaunchedEffect(Unit) {
        messages.add("系统: 等待数据...")
    }
    
    DisposableEffect(Unit) {
        UdpCarController.setOnDataReceivedListener { data ->
            if (data.contains("#REQ_ID#")) {
                hasUnreadRequest = true
            }
            
            if (data.startsWith("#IPS#")) {
                try {
                    val content = data.substring(5)
                    val parts = content.split(",", limit = 4)
                    if (parts.size == 4) {
                        val x = parts[0].toFloatOrNull() ?: 0f
                        val y = parts[1].toFloatOrNull() ?: 0f
                        val colorInt = parts[2].toIntOrNull() ?: 0
                        val rawText = parts[3]
                        val color = rgb565ToColor(colorInt)
                        
                        // Handle newlines in text: split into multiple lines with 50px spacing (IPS_LINE_H)
                        val lines = rawText.split("\n", "\\n")
                        lines.forEachIndexed { index, lineText ->
                            if (lineText.isNotEmpty()) {
                                val currentY = y + index * 50f // 50 matches IPS_LINE_H in WIFI_SPI.h
                                
                                // Smart Proximity Detection: Remove existing texts within 15 pixels
                                val keysToRemove = ipsTexts.filter { (_, item) ->
                                    val dx = x - item.x
                                    val dy = currentY - item.y
                                    (dx * dx + dy * dy) <= 225 // 15^2 = 225
                                }.keys
                                keysToRemove.forEach { ipsTexts.remove(it) }

                                // Use "x,y" as key to replace existing text at same location
                                val key = "${x.toInt()},${currentY.toInt()}"
                                ipsTexts[key] = IpsText(x, currentY, color, lineText, System.currentTimeMillis())
                            }
                        }
                        
                        // Optional: Clean up very old items if map gets too big (though key collision handles most)
                        if (ipsTexts.size > 200) {
                            // Remove oldest
                            val oldestKey = ipsTexts.entries.minByOrNull { it.value.timestamp }?.key
                            if (oldestKey != null) ipsTexts.remove(oldestKey)
                        }
                    }
                } catch (e: Exception) {
                    Log.e("IPS", "Error parsing: $data", e)
                }
            } else if (data.startsWith("#MAP#")) {
                val payload = data.removePrefix("#MAP#")
                val lines = payload.split("\r\n", "\n", "\r", "\\n")
                    .map { it.trimEnd() }
                    .filter { it.isNotBlank() }
                if (lines.isNotEmpty()) {
                    val normalized = lines.take(12).map { line ->
                        // Keep @ (initial static car position) but sanitize nulls
                        val cleaned = line.replace("\u0000", "")
                        when {
                            cleaned.length >= 16 -> cleaned.substring(0, 16)
                            else -> cleaned.padEnd(16, '-')
                        }
                    }
                    mapLines = normalized
                }
            } else if (data.startsWith("#POS#")) {
                val payload = data.removePrefix("#POS#")
                // Format: x,y
                val parts = payload.split(",")
                if (parts.size >= 2) {
                    val x = parts[0].toFloatOrNull() ?: 0f
                    val y = parts[1].toFloatOrNull() ?: 0f
                    
                    lastMcuPos = x to y
                    
                    if (useGlobalPosition) {
                        // Absolute position mode
                        // MCU sends absolute coordinates (cm) based on 0-based grid index
                        // x = col * 20, y = row * 20
                        val unitsPerGrid = 20.0f
                        
                        // x corresponds to Column (horizontal), y to Row (vertical)
                        // Note: MCU uses (grid_index + 1) * 20 for absolute position
                        val newC = (x / unitsPerGrid) - 1.0f
                        val newR = (y / unitsPerGrid) - 1.0f
                        
                        // Clamp to map bounds (12x16)
                        val clampedR = newR.coerceIn(0f, 11.99f)
                        val clampedC = newC.coerceIn(0f, 15.99f)
                        
                        globalCarPoint = FloatPoint(clampedR, clampedC)
                    }
                }
            } else if (data.startsWith("#CAR#")) {
                val payload = data.removePrefix("#CAR#")
                lastCarRaw = payload // Update debug info
                // Support negative coordinates and spaces: "r,c;dr,dc"
                // e.g. "10,5;0.5,-0.5" or "10, 5; 0.5, -0.5"
                val regex = Regex("""(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*;\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)""")
                val match = regex.find(payload)
                if (match != null) {
                    val r = match.groupValues[1].toFloat()
                    val c = match.groupValues[2].toFloat()
                    val dr = match.groupValues[3].toFloat()
                    val dc = match.groupValues[4].toFloat()
                    carPoint = FloatPoint(r, c)
                    carVec = dr to dc
                } else {
                    Log.w("CAR_PARSE", "Failed to parse: $payload")
                }
            } else {
                messages.add("小车: $data")
                connectionInfo = UdpCarController.getConnectionInfo()
            }
        }
        onDispose {}
    }
    
    LaunchedEffect(messages.size) {
        if (messages.isNotEmpty()) {
            try {
                listState.animateScrollToItem(messages.lastIndex)
            } catch (e: Exception) { }
        }
    }
    
    if (showLogPage) {
        LogPage(
            messages = messages,
            listState = listState,
            inputMessage = inputMessage,
            onInputChange = { inputMessage = it },
            onSend = {
                if (inputMessage.isNotBlank()) {
                    messages.add("我: $inputMessage")
                    UdpCarController.sendCommand(inputMessage)
                    inputMessage = ""
                }
            },
            onBack = { showLogPage = false },
            onDirectSend = { cmd ->
                messages.add("我: $cmd")
                UdpCarController.sendCommand(cmd)
            }
        )
    } else {
        Column(
            modifier = Modifier.fillMaxSize().background(MaterialTheme.colorScheme.background),
            horizontalAlignment = Alignment.CenterHorizontally
        ) {
            if (UdpCarController.isConnected()) {
                Row(modifier = Modifier.fillMaxSize()) {
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxHeight()
                        .padding(2.dp)
                        .border(3.dp, Color.Blue, RoundedCornerShape(4.dp))
                ) {
                    VirtualIpsScreen(texts = ipsTexts.values.toList(), modifier = Modifier.fillMaxSize())
                }

                Column(
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxHeight()
                        .padding(6.dp),
                    horizontalAlignment = Alignment.CenterHorizontally,
                    verticalArrangement = Arrangement.Center
                ) {
                    // PID Sliders
                    Column(modifier = Modifier.fillMaxWidth().padding(bottom = 2.dp)) {
                        // Added Controls: Reset and Enable Switch
                        Row(
                            modifier = Modifier.fillMaxWidth().padding(bottom = 1.dp),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            Button(
                                onClick = {
                                    pidP = 0f
                                    pidI = 0f
                                    pidD = 0f
                                    sendPid()
                                },
                                modifier = Modifier.height(30.dp),
                                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp)
                            ) {
                                Text("一键归零", fontSize = 11.sp)
                            }
                            
                            Row(verticalAlignment = Alignment.CenterVertically) {
                                Text("允许调节", fontSize = 11.sp, modifier = Modifier.padding(end = 4.dp))
                                Switch(
                                    checked = isPidEnabled,
                                    onCheckedChange = { 
                                        isPidEnabled = it
                                        if (it) sendPid()
                                    },
                                    modifier = Modifier.scale(0.7f)
                                )
                            }
                        }

                        PIDSlider(label = "P", value = pidP, onValueChange = { pidP = it; sendPid() })
                        PIDSlider(label = "I", value = pidI, onValueChange = { pidI = it; sendPid() })
                        PIDSlider(label = "D", value = pidD, onValueChange = { pidD = it; sendPid() })
                    }
                    
                    Spacer(modifier = Modifier.height(6.dp))

                    Box(
                        modifier = Modifier
                            .fillMaxWidth()
                            .aspectRatio(16f / 12f)
                            .border(1.5.dp, Color(0xFF1DE9B6), RoundedCornerShape(6.dp))
                            .background(Color.Black)
                            .padding(4.dp)
                    ) {
                        // Determine which map/car to show
                        val displayMapLines = if (mapLines.isNotEmpty()) {
                            mapLines
                        } else {
                            // Static Wall Map (12x16)
                            List(12) { r ->
                                if (r == 0 || r == 11) "################"
                                else "#              #"
                            }
                        }
                        
                        val displayCarPoint = if (useGlobalPosition) globalCarPoint else carPoint
                        val displayCarVec = if (useGlobalPosition) globalCarVec else carVec
                        
                        SemanticMapView(
                            mapLines = displayMapLines,
                            path = emptyList(),
                            carPoint = displayCarPoint,
                            carVec = displayCarVec,
                            modifier = Modifier.fillMaxSize()
                        )
                    }
                    
                    Spacer(modifier = Modifier.height(30.dp))
                }

                Column(modifier = Modifier.weight(1.2f).fillMaxHeight()) {
                    Row(
                        modifier = Modifier.fillMaxWidth().padding(horizontal = 8.dp, vertical = 6.dp),
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.SpaceBetween
                    ) {
                        Text(text = connectionInfo, style = MaterialTheme.typography.bodyMedium)
                        Row(verticalAlignment = Alignment.CenterVertically) {
                            Box {
                                Button(
                                    onClick = { 
                                        showLogPage = true 
                                        hasUnreadRequest = false
                                    },
                                    contentPadding = PaddingValues(horizontal = 10.dp, vertical = 4.dp),
                                    modifier = Modifier.height(34.dp)
                                ) {
                                    Text("日志", fontSize = 12.sp)
                                }
                                if (hasUnreadRequest) {
                                    Box(
                                        modifier = Modifier
                                            .size(10.dp)
                                            .background(Color.Red, RoundedCornerShape(50))
                                            .align(Alignment.TopEnd)
                                    )
                                }
                            }
                            Spacer(modifier = Modifier.width(8.dp))
                            Button(
                                onClick = onDisconnect,
                                colors = ButtonDefaults.buttonColors(containerColor = MaterialTheme.colorScheme.error),
                                contentPadding = PaddingValues(horizontal = 10.dp, vertical = 4.dp),
                                modifier = Modifier.height(34.dp)
                            ) {
                                Text("断开", fontSize = 12.sp)
                            }
                        }
                    }

                    Box(
                        modifier = Modifier.fillMaxWidth().weight(1f)
                    ) {
                        // Toggle Button for Global Position Mode (Floating Top-Left)
                        Box(
                            modifier = Modifier
                                .align(Alignment.TopStart)
                                .padding(start = 2.dp, top = 2.dp)
                                .zIndex(1f) // Ensure it's above other elements
                        ) {
                           FilledTonalButton(
                               onClick = { 
                                   useGlobalPosition = !useGlobalPosition
                                   if (useGlobalPosition) {
                                        // Capture start state when toggling ON
                                        startMcuPos = lastMcuPos
                                        
                                        var initialGrid: GridPoint? = null
                                        if (carPoint != null) {
                                            initialGrid = GridPoint(carPoint!!.row.toInt(), carPoint!!.col.toInt())
                                        }

                                        if (initialGrid == null && mapLines.isNotEmpty()) {
                                            // Search for @ in mapLines to find initial position
                                            for (r in mapLines.indices) {
                                                val c = mapLines[r].indexOf('@')
                                                if (c != -1) {
                                                    initialGrid = GridPoint(r, c)
                                                    break
                                                }
                                            }
                                        }
                                        
                                        // Use found grid or default (5, 1)
                                        startCarGrid = initialGrid ?: GridPoint(5, 1)
                                        globalCarPoint = FloatPoint(startCarGrid!!.row.toFloat(), startCarGrid!!.col.toFloat())
                                        globalCarVec = carVec ?: (0f to 0f)
                                    }
                               },
                               colors = ButtonDefaults.filledTonalButtonColors(
                                containerColor = if (useGlobalPosition) Color(0xFF2962FF) else Color(0xFFE0E0E0),
                                contentColor = if (useGlobalPosition) Color.White else Color.Black
                            ),
                               contentPadding = PaddingValues(horizontal = 8.dp, vertical = 4.dp),
                               modifier = Modifier.height(28.dp)
                           ) {
                               Text(if (useGlobalPosition) "定位:ON" else "定位:OFF", fontSize = 10.sp)
                           }
                        }

                        Column(
                            modifier = Modifier.fillMaxSize(),
                            horizontalAlignment = Alignment.CenterHorizontally
                        ) {
                            // Debug Info Display
                        if (lastCarRaw.isNotEmpty()) {
                            Text(
                                text = "Car: ${carPoint?.row ?: "?"},${carPoint?.col ?: "?"} Raw: $lastCarRaw",
                                style = MaterialTheme.typography.bodySmall,
                                color = Color.Gray,
                                modifier = Modifier.padding(bottom = 4.dp)
                            )
                        }
                        
                        Box(modifier = Modifier.size(120.dp)) {
                            Button(
                                onClick = { UdpCarController.sendCommand("BTN_UP") },
                                modifier = Modifier.align(Alignment.TopCenter).size(40.dp),
                                contentPadding = PaddingValues(0.dp)
                            ) { Text("▲") }
                            Button(
                                onClick = { UdpCarController.sendCommand("BTN_DOWN") },
                                modifier = Modifier.align(Alignment.BottomCenter).size(40.dp),
                                contentPadding = PaddingValues(0.dp)
                            ) { Text("▼") }
                            Button(
                                onClick = { UdpCarController.sendCommand("BTN_LEFT") },
                                modifier = Modifier.align(Alignment.CenterStart).size(40.dp),
                                contentPadding = PaddingValues(0.dp)
                            ) { Text("◀") }
                            Button(
                                onClick = { UdpCarController.sendCommand("BTN_RIGHT") },
                                modifier = Modifier.align(Alignment.CenterEnd).size(40.dp),
                                contentPadding = PaddingValues(0.dp)
                            ) { Text("▶") }
                            Button(
                                onClick = { UdpCarController.sendCommand("BTN_MID") },
                                modifier = Modifier.align(Alignment.Center).size(40.dp),
                                contentPadding = PaddingValues(0.dp)
                            ) { Text("●") }
                        }
                        Spacer(modifier = Modifier.height(10.dp))
                        VirtualJoystick(
                            label = "方向控制",
                            diameter = 140.dp,
                            onMove = { angle, strength ->
                                val command = calculateJoystickCommand(angle, strength)
                                if (command != null) {
                                    UdpCarController.sendCommand(command)
                                }
                            }
                        )
                    }
                    }
                }
            }
            } else {
                Box(modifier = Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
                    Text("请连接小车")
                }
            }
        }
    }
}

// Replaced calculateDirectionCommand with calculateJoystickCommand to match MCU format
private fun calculateJoystickCommand(angleDeg: Double, strength: Double): String? {
    if (strength < 0.1) return "LX0LY0RX0RY0"
    
    // Convert angle to radians
    val angleRad = Math.toRadians(angleDeg)
    
    // Calculate RX and RY (Right Joystick)
    // Map strength (0-1) to -100 to 100
    // cos(0) = 1 (Right), sin(0) = 0
    // cos(-90) = 0, sin(-90) = -1 (Up)
    
    // Note: VirtualJoystick gives angle where 0 is Right, -90 is Up.
    // Screen coordinates: X increases right, Y increases down.
    // Usually for cars:
    // RY: Forward/Backward (Throttle). Forward usually positive? Or negative?
    // Let's assume Forward (Up on screen) is positive RY.
    // Since Up is -90 deg, sin(-90) is -1. So we invert Y.
    
    val rx = (strength * cos(angleRad) * 100).toInt()
    val ry = -(strength * sin(angleRad) * 100).toInt() // Invert Y so Up is positive
    
    // Clamp to -100..100
    val clampedRx = rx.coerceIn(-100, 100)
    val clampedRy = ry.coerceIn(-100, 100)
    
    return "LX0LY0RX${clampedRx}RY${clampedRy}"
}

@Composable
fun VirtualJoystick(
    label: String,
    diameter: Dp = 150.dp,
    onMove: (angle: Double, strength: Double) -> Unit
) {
    var center by remember { mutableStateOf(Offset.Zero) }
    var position by remember { mutableStateOf(Offset.Zero) }
    var radius by remember { mutableStateOf(0f) }
    var isPressed by remember { mutableStateOf(false) }
    var hasInitialized by remember { mutableStateOf(false) }
    
    // Use Animatable for precise control over snapping vs animating
    val animatedPosition = remember { Animatable(Offset.Zero, Offset.VectorConverter) }
    
    // Handle layout changes
    val sizeModifier = Modifier.onSizeChanged { size ->
        center = Offset(size.width / 2f, size.height / 2f)
        radius = size.width / 2f
    }
    
    // Drive the animation
    // Split into two effects to handle layout changes vs user interaction
    
    // 1. Handle layout changes (center shift) - SNAP to avoid drift
    LaunchedEffect(center) {
        if (!isPressed && hasInitialized && center != Offset.Zero) {
            animatedPosition.snapTo(center)
        }
    }
    
    // 2. Handle user interaction - Animate on release
    LaunchedEffect(isPressed, position) {
        if (radius == 0f) return@LaunchedEffect
        
        val target = if (isPressed) position else center
        
        if (!hasInitialized) {
            // First valid layout pass - snap to center to avoid fly-in
            if (center != Offset.Zero) {
                animatedPosition.snapTo(target)
                hasInitialized = true
            }
        } else {
            if (isPressed) {
                animatedPosition.snapTo(target)
            } else {
                animatedPosition.animateTo(target, tween(durationMillis = 150))
            }
        }
    }
    
    // Drive data transmission from the animated position
    LaunchedEffect(animatedPosition.value) {
        if (hasInitialized && radius > 0) {
            val angle = calculateAngle(center, animatedPosition.value)
            val strength = calculateStrength(center, animatedPosition.value, radius)
            onMove(angle, strength)
        }
    }
    
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(text = label, style = MaterialTheme.typography.bodyLarge)
        Spacer(modifier = Modifier.height(8.dp))
        
        Box(
            modifier = Modifier
                .size(diameter)
                .then(sizeModifier)
                .pointerInput(Unit) {
                    detectDragGestures(
                        onDragStart = { offset ->
                            isPressed = true
                            position = offset
                        },
                        onDrag = { change, _ ->
                            position = change.position
                        },
                        onDragEnd = { 
                            isPressed = false
                            position = center
                            // Ensure 0 is sent when released
                            onMove(0.0, 0.0)
                        },
                        onDragCancel = {
                            isPressed = false
                            position = center
                            // Ensure 0 is sent when cancelled
                            onMove(0.0, 0.0)
                        }
                    )
                }
        ) {
            Canvas(modifier = Modifier.fillMaxSize()) {
                // Draw background circle
                drawCircle(
                    color = Color.LightGray,
                    center = center,
                    radius = radius,
                    alpha = 0.3f
                )
                
                // Limit joystick position to circle
                val limitedPosition = limitToCircle(animatedPosition.value, center, radius)
                
                // Draw joystick knob
                drawCircle(
                    color = Color.Blue,
                    center = limitedPosition,
                    radius = radius * 0.3f,
                    alpha = 0.7f
                )
            }
        }
    }
}

private fun limitToCircle(point: Offset, center: Offset, radius: Float): Offset {
    val dx = point.x - center.x
    val dy = point.y - center.y
    val distance = sqrt(dx * dx + dy * dy)
    
    return if (distance > radius) {
        val ratio = radius / distance
        Offset(center.x + dx * ratio, center.y + dy * ratio)
    } else {
        point
    }
}

private fun calculateAngle(center: Offset, position: Offset): Double {
    val dx = position.x - center.x
    val dy = position.y - center.y
    return Math.toDegrees(atan2(dy.toDouble(), dx.toDouble()))
}

private fun calculateStrength(center: Offset, position: Offset, radius: Float): Double {
    val dx = position.x - center.x
    val dy = position.y - center.y
    val distance = sqrt((dx * dx + dy * dy).toDouble())
    return min(1.0, distance / radius)
}

private fun calculateDirectionCommand(angle: Double, strength: Double): String? {
    // Deprecated but kept to avoid compilation errors if referenced elsewhere
    return calculateJoystickCommand(angle, strength)
}

data class IpsText(val x: Float, val y: Float, val color: Color, val text: String, val timestamp: Long)

data class GridPoint(val row: Int, val col: Int)
data class FloatPoint(val row: Float, val col: Float)

fun rgb565ToColor(rgb565: Int): Color {
    val r = (rgb565 shr 11) and 0x1F
    val g = (rgb565 shr 5) and 0x3F
    val b = (rgb565) and 0x1F
    
    return Color(
        red = (r * 255 / 31),
        green = (g * 255 / 63),
        blue = (b * 255 / 31)
    )
}

@Composable
fun VirtualIpsScreen(texts: List<IpsText>, modifier: Modifier = Modifier) {
    val textMeasurer = rememberTextMeasurer()
    
    // Pre-calculate the reference baseline using a standard Chinese character
    // This ensures we align everything to the "full height" of Chinese text
    val refStyle = TextStyle(
        fontSize = 14.sp,
        fontFamily = FontFamily.Monospace,
        platformStyle = PlatformTextStyle(includeFontPadding = false)
    )
    val refLayout = remember(textMeasurer) {
        textMeasurer.measure("国", refStyle)
    }
    val refBaseline = refLayout.firstBaseline

    Box(modifier = modifier.background(Color.Black)) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            drawRect(color = Color.DarkGray, style = androidx.compose.ui.graphics.drawscope.Stroke(width = 2f))
            texts.forEach { item ->
                val style = TextStyle(
                    color = item.color, 
                    fontSize = 14.sp,
                    fontFamily = FontFamily.Monospace,
                    platformStyle = PlatformTextStyle(includeFontPadding = false)
                )
                
                // Measure the actual text to get its specific baseline
                val textLayout = textMeasurer.measure(item.text, style)
                
                // Calculate Y offset to align baselines
                // If textLayout.firstBaseline is smaller than refBaseline (e.g. English vs Chinese),
                // we push it down by the difference.
                val yOffset = refBaseline - textLayout.firstBaseline
                
                drawText(
                    textLayoutResult = textLayout,
                    topLeft = Offset(item.x, item.y + yOffset)
                )
            }
        }
    }
}

@Composable
fun LogPage(
    messages: List<String>,
    listState: LazyListState,
    inputMessage: String,
    onInputChange: (String) -> Unit,
    onSend: () -> Unit,
    onBack: () -> Unit,
    onDirectSend: (String) -> Unit
) {
    Column(
        modifier = Modifier.fillMaxSize().background(MaterialTheme.colorScheme.background)
    ) {
        Row(
            modifier = Modifier.fillMaxWidth().padding(8.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text(text = "消息日志 - 收到请求请点击对应按钮", style = MaterialTheme.typography.bodyMedium)
            Button(
                onClick = onBack,
                contentPadding = PaddingValues(horizontal = 12.dp, vertical = 4.dp),
                modifier = Modifier.height(34.dp)
            ) {
                Text("返回", fontSize = 12.sp)
            }
        }
        
        // Response Buttons
        Column(modifier = Modifier.fillMaxWidth().padding(horizontal = 8.dp, vertical = 4.dp)) {
            Text("箱子 (Box):", style = MaterialTheme.typography.bodySmall, color = Color.Gray)
            androidx.compose.foundation.lazy.LazyRow(
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                modifier = Modifier.fillMaxWidth().padding(bottom = 4.dp)
            ) {
                items(('A'..'J').toList()) { char ->
                    Button(
                        onClick = { onDirectSend("BTN_$char") },
                        contentPadding = PaddingValues(0.dp),
                        modifier = Modifier.width(40.dp).height(36.dp)
                    ) {
                        Text(char.toString())
                    }
                }
            }
            
            Text("目标 (Target):", style = MaterialTheme.typography.bodySmall, color = Color.Gray)
            androidx.compose.foundation.lazy.LazyRow(
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                modifier = Modifier.fillMaxWidth()
            ) {
                items((0..9).toList()) { num ->
                    Button(
                        onClick = { onDirectSend("BTN_$num") },
                        contentPadding = PaddingValues(0.dp),
                        modifier = Modifier.width(40.dp).height(36.dp)
                    ) {
                        Text(num.toString())
                    }
                }
            }
        }

        Box(
            modifier = Modifier
                .fillMaxWidth()
                .weight(1f)
                .background(MaterialTheme.colorScheme.surfaceVariant)
                .padding(4.dp)
        ) {
            LazyColumn(state = listState, contentPadding = PaddingValues(4.dp)) {
                items(messages) { message ->
                    Text(text = message, modifier = Modifier.padding(2.dp))
                }
            }
        }
        Row(modifier = Modifier.fillMaxWidth().padding(6.dp)) {
            OutlinedTextField(
                value = inputMessage,
                onValueChange = onInputChange,
                modifier = Modifier.weight(1f),
                label = { Text("CMD") }
            )
            Spacer(modifier = Modifier.width(6.dp))
            Button(onClick = onSend) { Text("Send") }
        }
    }
}

@Composable
fun SemanticMapView(
    mapLines: List<String>,
    path: List<GridPoint>,
    carPoint: FloatPoint?,
    carVec: Pair<Float, Float>?,
    modifier: Modifier = Modifier
) {
    val rows = 12
    val cols = 16
    Canvas(modifier = modifier) {
        val cellSize = min(size.width / cols, size.height / rows)
        val mapWidth = cellSize * cols
        val mapHeight = cellSize * rows
        val offsetX = (size.width - mapWidth) / 2f
        val offsetY = (size.height - mapHeight) / 2f

        for (r in 0 until rows) {
            val line = if (r < mapLines.size) mapLines[r] else ""
            for (c in 0 until cols) {
                val ch = if (c < line.length) line[c] else '-'
                val color = when {
                    ch == '#' -> Color(0xFF424242) // Wall Block (Black-Gray)
                    ch == '$' || ch in 'A'..'I' -> Color(0xFFFFD54F) // Movable Box (Yellow)
                    ch == '.' || ch in '0'..'9' -> Color(0xFFAB47BC) // Destination Box (Purple)
                    ch == '*' -> Color(0xFFE53935) // Bomb (Red)
                    ch == '@' -> Color(0xFF1DE9B6) // Car Model (Green/Cyan)
                    ch == ' ' || ch == '-' -> Color(0xFF2196F3) // Empty Space (Medium Blue)
                    else -> Color(0xFF2196F3) // Default to Empty Space Blue instead of Black for unknown chars
                }
                drawRect(
                    color = color,
                    topLeft = Offset(offsetX + c * cellSize, offsetY + r * cellSize),
                    size = androidx.compose.ui.geometry.Size(cellSize - 1f, cellSize - 1f)
                )
            }
        }

        path.forEach { p ->
            if (p.row in 0 until rows && p.col in 0 until cols) {
                val center = Offset(
                    offsetX + p.col * cellSize + cellSize / 2f,
                    offsetY + p.row * cellSize + cellSize / 2f
                )
                drawCircle(
                    color = Color(0xFF00BCD4),
                    center = center,
                    radius = cellSize * 0.22f,
                    alpha = 0.8f
                )
            }
        }

        val car = carPoint
        if (car != null) {
            val center = Offset(
                offsetX + car.col * cellSize + cellSize / 2f,
                offsetY + car.row * cellSize + cellSize / 2f
            )
            // Draw square for active car
            val squareSize = cellSize * 0.7f
            drawRect(
                color = Color(0xFF1DE9B6), // Vibrant Cyan-Green
                topLeft = Offset(center.x - squareSize / 2f, center.y - squareSize / 2f),
                size = androidx.compose.ui.geometry.Size(squareSize, squareSize)
            )
            val vec = carVec
            if (vec != null) {
                // Draw vector arrow
                // vec.first is dr (row change, y), vec.second is dc (col change, x)
                val vecX = vec.second * cellSize * 0.7f
                val vecY = vec.first * cellSize * 0.7f
                
                val end = Offset(
                    center.x + vecX,
                    center.y + vecY
                )
                
                // Main shaft
                drawLine(
                    color = Color(0xFFFFF176),
                    start = center,
                    end = end,
                    strokeWidth = 3f
                )
                
                // Arrow head
                val angle = atan2(vecY.toDouble(), vecX.toDouble())
                val arrowLen = cellSize * 0.25f
                val arrowAngle = Math.PI / 6.0 // 30 degrees
                
                // Wing 1
                drawLine(
                    color = Color(0xFFFFF176),
                    start = end,
                    end = Offset(
                        (end.x - arrowLen * cos(angle - arrowAngle)).toFloat(),
                        (end.y - arrowLen * sin(angle - arrowAngle)).toFloat()
                    ),
                    strokeWidth = 3f
                )
                
                // Wing 2
                drawLine(
                    color = Color(0xFFFFF176),
                    start = end,
                    end = Offset(
                        (end.x - arrowLen * cos(angle + arrowAngle)).toFloat(),
                        (end.y - arrowLen * sin(angle + arrowAngle)).toFloat()
                    ),
                    strokeWidth = 3f
                )
            }
        }
    }
}
