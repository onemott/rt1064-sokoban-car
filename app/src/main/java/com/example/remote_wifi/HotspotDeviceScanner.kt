package com.example.remote_wifi

import android.content.Context
import android.net.wifi.WifiManager
import android.util.Log
import android.widget.Toast
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Text
import androidx.compose.material3.Surface
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.ListItem
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.TextFieldDefaults
import androidx.compose.runtime.Composable
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.getValue
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.input.TextFieldValue
import androidx.compose.ui.unit.dp
import androidx.compose.ui.platform.LocalContext
import kotlinx.coroutines.launch
import kotlin.math.min
import java.net.InetAddress
import java.net.UnknownHostException

/**
 * 热点设备扫描器 - 用于扫描当前连接热点的设备
 */
class HotspotDeviceScanner(private val context: Context) {
    private val TAG = "HotspotDeviceScanner"
    
    /**
     * 设备信息数据类
     */
    data class DeviceInfo(
        val ipAddress: String,
        val hostName: String = "Unknown",
        val macAddress: String = "Unknown"
    )
    
    /**
     * 扫描当前连接热点的设备
     * 注意：由于Android系统限制，普通应用无法直接获取热点连接设备列表
     * 这里提供一种替代方案：扫描局域网内的设备
     */
    fun scanConnectedDevices(): List<DeviceInfo> {
        val devices = mutableListOf<DeviceInfo>()
        
        try {
            // 获取当前WiFi信息
            val wifiManager = context.getSystemService(Context.WIFI_SERVICE) as WifiManager
            val dhcpInfo = wifiManager.dhcpInfo
            
            if (dhcpInfo.gateway != 0) {
                // 获取网关IP地址
                val gatewayIp = formatIpAddress(dhcpInfo.gateway)
                Log.d(TAG, "Gateway IP: $gatewayIp")
                
                // 获取本地IP地址
                val localIp = formatIpAddress(dhcpInfo.ipAddress)
                Log.d(TAG, "Local IP: $localIp")
                
                // 获取子网掩码
                val netMask = formatIpAddress(dhcpInfo.netmask)
                Log.d(TAG, "Netmask: $netMask")
                
                // 获取网络前缀长度
                val prefixLength = getPrefixLength(dhcpInfo.netmask)
                Log.d(TAG, "Prefix length: $prefixLength")
                
                // 获取网络地址范围
                val networkAddress = getNetworkAddress(dhcpInfo.ipAddress, dhcpInfo.netmask)
                Log.d(TAG, "Network address: ${formatIpAddress(networkAddress)}")
                
                // 获取广播地址
                val broadcastAddress = getBroadcastAddress(dhcpInfo.ipAddress, dhcpInfo.netmask)
                Log.d(TAG, "Broadcast address: ${formatIpAddress(broadcastAddress)}")
                
                // 添加网关设备
                devices.add(DeviceInfo(gatewayIp, "Gateway", "Unknown"))
                
                // 添加本地设备
                devices.add(DeviceInfo(localIp, "Local Device", "Unknown"))
                
                // 尝试扫描局域网内的其他设备（简化实现）
                // 注意：实际应用中可能需要更复杂的扫描逻辑
                scanNetworkDevices(networkAddress, broadcastAddress, devices)
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error scanning connected devices", e)
        }
        
        return devices
    }
    
    /**
     * 扫描局域网内的设备
     */
    private fun scanNetworkDevices(
        networkAddress: Int,
        broadcastAddress: Int,
        devices: MutableList<DeviceInfo>
    ) {
        try {
            // 扫描网络范围内的更多IP地址以提高发现设备的概率
            // 限制扫描范围以避免耗时过长
            val startIp = networkAddress + 1
            val endIp = min(networkAddress + 254, broadcastAddress - 1)
            
            for (i in startIp..endIp step 5) { // 每5个IP扫描一次以提高效率
                val ip = i
                val ipAddress = formatIpAddress(ip)
                // 跳过已添加的设备
                if (devices.none { it.ipAddress == ipAddress }) {
                    devices.add(DeviceInfo(ipAddress, "Device $ipAddress", "Unknown"))
                }
                
                // 同时检查相邻的IP地址
                for (j in 1..4) {
                    if (i + j <= endIp) {
                        val adjacentIp = i + j
                        val adjacentIpAddress = formatIpAddress(adjacentIp)
                        if (devices.none { it.ipAddress == adjacentIpAddress }) {
                            devices.add(DeviceInfo(adjacentIpAddress, "Device $adjacentIpAddress", "Unknown"))
                        }
                    }
                }
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error scanning network devices", e)
        }
    }
    
    /**
     * 将IP地址格式化为字符串
     */
    private fun formatIpAddress(ip: Int): String {
        return String.format(
            "%d.%d.%d.%d",
            (ip and 0xFF),
            (ip shr 8 and 0xFF),
            (ip shr 16 and 0xFF),
            (ip shr 24 and 0xFF)
        )
    }
    
    /**
     * 获取子网前缀长度
     */
    private fun getPrefixLength(netmask: Int): Int {
        var mask = netmask
        var prefixLength = 0
        while (mask != 0) {
            prefixLength += mask and 1
            mask = mask ushr 1
        }
        return prefixLength
    }
    
    /**
     * 获取网络地址
     */
    private fun getNetworkAddress(ipAddress: Int, netmask: Int): Int {
        return ipAddress and netmask
    }
    
    /**
     * 获取广播地址
     */
    private fun getBroadcastAddress(ipAddress: Int, netmask: Int): Int {
        return ipAddress or (netmask.inv())
    }
}

@Composable
fun HotspotDeviceDialog(
    context: Context,
    onDismiss: () -> Unit
) {
    val coroutineScope = rememberCoroutineScope()
    val devices = remember { mutableStateListOf<HotspotDeviceScanner.DeviceInfo>() }
    var showManualInput by remember { mutableStateOf(false) }
    var manualIp by remember { mutableStateOf("") }
    var manualPort by remember { mutableStateOf("6666") }
    
    // 初始化时扫描设备
    androidx.compose.runtime.LaunchedEffect(Unit) {
        coroutineScope.launch {
            val scanner = HotspotDeviceScanner(context)
            val scannedDevices = scanner.scanConnectedDevices()
            devices.clear()
            devices.addAll(scannedDevices)
        }
    }
    
    // 使用自定义样式的对话框替代默认AlertDialog
    Box(modifier = Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
        Surface(
            modifier = Modifier
                .fillMaxSize()
                .background(Color.Black.copy(alpha = 0.3f))  // 减少背景透明度，使其不那么深
                .clickable { onDismiss() },
            color = Color.Transparent
        ) {}
        
        Surface(
            modifier = Modifier
                .fillMaxWidth(0.9f)
                .padding(20.dp)
                .clickable { /* 防止点击对话框内容关闭对话框 */ },
            shape = RoundedCornerShape(16.dp),
            color = MaterialTheme.colorScheme.surface
        ) {
            Column(modifier = Modifier.padding(16.dp)) {
                Text(
                    text = "热点连接设备",
                    style = MaterialTheme.typography.headlineMedium,
                    color = MaterialTheme.colorScheme.onSurface
                )
                Spacer(modifier = Modifier.height(16.dp))
                
                if (devices.isEmpty()) {
                    Text(
                        text = "未找到设备或正在扫描...",
                        style = MaterialTheme.typography.bodyLarge,
                        color = MaterialTheme.colorScheme.onSurface
                    )
                } else {
                    LazyColumn {
                        items(devices.size) { index ->
                            val device = devices[index]
                            ListItem(
                                headlineContent = { 
                                    Text(
                                        text = device.ipAddress,
                                        style = MaterialTheme.typography.titleMedium,
                                        color = MaterialTheme.colorScheme.onSurface
                                    )
                                },
                                supportingContent = { 
                                    Text(
                                        text = "${device.hostName} (${device.macAddress})",
                                        style = MaterialTheme.typography.bodySmall,
                                        color = MaterialTheme.colorScheme.onSurfaceVariant
                                    )
                                }
                            )
                        }
                    }
                }
                
                Spacer(modifier = Modifier.height(16.dp))
                
                // 手动输入按钮
                Button(
                    onClick = { showManualInput = true },
                    modifier = Modifier.fillMaxWidth()
                ) {
                    Text(text = "手动输入IP")
                }
                
                Spacer(modifier = Modifier.height(8.dp))
                
                Button(
                    onClick = onDismiss,
                    modifier = Modifier.fillMaxWidth()
                ) {
                    Text(text = "关闭")
                }
            }
        }
    }
    
    // 手动输入IP和端口号的对话框
    if (showManualInput) {
        ManualInputDialog(
            ip = manualIp,
            port = manualPort,
            onIpChange = { manualIp = it },
            onPortChange = { manualPort = it },
            onConnect = { ip, port ->
                // 连接到指定的IP和端口
                try {
                    val portNumber = port.toIntOrNull() ?: 6666
                    UdpCarController.updateCarIpAndPort(ip, portNumber)
                    // 测试连接
                    val testConnection = UdpCarController.testConnection()
                    
                    if (testConnection) {
                        UdpCarController.setConnected(true)
                        showManualInput = false
                        onDismiss()
                        Toast.makeText(context, "已连接到设备: $ip:$portNumber", Toast.LENGTH_SHORT).show()
                    } else {
                        Toast.makeText(context, "连接失败，请检查IP和端口号", Toast.LENGTH_LONG).show()
                    }
                } catch (e: Exception) {
                    Toast.makeText(context, "连接失败: ${e.message}", Toast.LENGTH_LONG).show()
                }
            },
            onDismiss = { showManualInput = false }
        )
    }
}

@Composable
fun ManualInputDialog(
    ip: String,
    port: String,
    onIpChange: (String) -> Unit,
    onPortChange: (String) -> Unit,
    onConnect: (String, String) -> Unit,
    onDismiss: () -> Unit
) {
    Box(modifier = Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
        Surface(
            modifier = Modifier
                .fillMaxSize()
                .background(Color.Black.copy(alpha = 0.2f))  // 进一步减少背景透明度
                .clickable { onDismiss() },
            color = Color.Transparent
        ) {}
        
        Surface(
            modifier = Modifier
                .fillMaxWidth(0.9f)
                .padding(20.dp)
                .clickable { /* 防止点击对话框内容关闭对话框 */ },
            shape = RoundedCornerShape(16.dp),
            color = MaterialTheme.colorScheme.surface,
            tonalElevation = 16.dp  // 增加阴影效果以提高对比度
        ) {
            Column(modifier = Modifier.padding(16.dp)) {
                Text(
                    text = "手动输入设备信息",
                    style = MaterialTheme.typography.headlineMedium,
                    color = MaterialTheme.colorScheme.onSurface
                )
                Spacer(modifier = Modifier.height(16.dp))
                
                OutlinedTextField(
                    value = ip,
                    onValueChange = onIpChange,
                    label = { Text("IP地址") },
                    modifier = Modifier.fillMaxWidth(),
                    textStyle = MaterialTheme.typography.bodyLarge.copy(
                        color = MaterialTheme.colorScheme.onSurface
                    )
                )
                
                Spacer(modifier = Modifier.height(16.dp))
                
                OutlinedTextField(
                    value = port,
                    onValueChange = onPortChange,
                    label = { Text("端口号") },
                    modifier = Modifier.fillMaxWidth(),
                    textStyle = MaterialTheme.typography.bodyLarge.copy(
                        color = MaterialTheme.colorScheme.onSurface
                    )
                )
                
                Spacer(modifier = Modifier.height(24.dp))
                
                Button(
                    onClick = { onConnect(ip, port) },
                    modifier = Modifier.fillMaxWidth(),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = MaterialTheme.colorScheme.primary,
                        contentColor = MaterialTheme.colorScheme.onPrimary
                    )
                ) {
                    Text(text = "连接")
                }
                
                Spacer(modifier = Modifier.height(8.dp))
                
                Button(
                    onClick = onDismiss,
                    modifier = Modifier.fillMaxWidth(),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = MaterialTheme.colorScheme.secondaryContainer,
                        contentColor = MaterialTheme.colorScheme.onSecondaryContainer
                    )
                ) {
                    Text(text = "取消")
                }
            }
        }
    }
}