package com.example.remote_wifi

import android.util.Log
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.launch
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.SocketException
import java.nio.charset.Charset

/**
 * UDP小车控制器 - 处理与小车的UDP通信
 */
object UdpCarController {
    private const val TAG = "UdpCarController"
    
    // 小车IP地址和端口（需要根据实际情况修改）
    private var CAR_IP = "192.168.43.100"
    private var CAR_PORT = 6666
    private var LOCAL_PORT = 8087
    private var LOCAL_IP_BIND: String? = null
    
    private var socket: DatagramSocket? = null
    private var onDataReceivedListener: ((String) -> Unit)? = null
    private var isReceiving = false
    private val coroutineScope = CoroutineScope(Dispatchers.IO + SupervisorJob())
    // 单次 Main 线程任务 (e.g. listener invoke) — 避免每次都 new CoroutineScope(Dispatchers.Main)
    // 导致泄漏;同样长生命周期 (== Application),单次 launch 后自然结束。
    private val mainScope = CoroutineScope(Dispatchers.Main + SupervisorJob())
    
    /**
     * 更新小车IP地址
     */
    fun updateCarIp(newIp: String) {
        CAR_IP = newIp
        Log.d(TAG, "Updated car IP to: $CAR_IP")
    }
    
    /**
     * 更新小车IP地址和端口号
     */
    fun updateCarIpAndPort(newIp: String, newPort: Int) {
        CAR_IP = newIp
        CAR_PORT = newPort
        Log.d(TAG, "Updated car IP to: $CAR_IP and port to: $CAR_PORT")
    }

    /**
     * 更新本地监听端口和绑定IP
     */
    fun updateLocalConfig(port: Int, ip: String? = null) {
        LOCAL_PORT = port
        // 如果IP为空、空白或者不完整（以.结尾），则视为null
        LOCAL_IP_BIND = if (ip.isNullOrBlank() || ip.endsWith(".")) null else ip
        Log.d(TAG, "Updated local config: port=$LOCAL_PORT, ip=$LOCAL_IP_BIND (original ip: $ip)")
    }
    
    /**
     * 获取当前小车IP地址
     */
    fun getCarIp(): String {
        return CAR_IP
    }

    fun getCarPort(): Int {
        return CAR_PORT
    }

    fun getLocalPort(): Int {
        return LOCAL_PORT
    }

    fun getLocalIpBind(): String? {
        return LOCAL_IP_BIND
    }
    
    /**
     * 初始化UDP连接
     * @return 是否初始化成功
     */
    fun initialize(): Boolean {
        try {
            close()
            if (LOCAL_IP_BIND != null) {
                val address = InetAddress.getByName(LOCAL_IP_BIND)
                socket = DatagramSocket(LOCAL_PORT, address)
                Log.d(TAG, "UDP socket initialized on $LOCAL_IP_BIND:$LOCAL_PORT")
            } else {
                socket = DatagramSocket(LOCAL_PORT)
                Log.d(TAG, "UDP socket initialized on port $LOCAL_PORT")
            }
            return true
        } catch (e: Exception) {
            Log.e(TAG, "Failed to initialize UDP socket", e)
            return false
        }
    }

    /**
     * 关闭UDP连接
     */
    fun close() {
        try {
            isReceiving = false
            socket?.close()
            socket = null
        } catch (e: Exception) {
            Log.e(TAG, "Error closing socket", e)
        }
    }
    
    /**
     * 发送控制指令到小车
     * @param command 指令字符串
     */
    fun sendCommand(command: String) {
        coroutineScope.launch {
            try {
                val s = socket
                if (s != null && !s.isClosed) {
                    val address = InetAddress.getByName(CAR_IP)
                    val buffer = command.toByteArray(Charset.forName("UTF-8"))
                    val packet = DatagramPacket(buffer, buffer.size, address, CAR_PORT)
                    
                    s.send(packet)
                    Log.d(TAG, "Sent command: $command")
                } else {
                    Log.w(TAG, "Socket is null or closed, cannot send command")
                }
            } catch (e: Exception) {
                Log.e(TAG, "Failed to send command: $command", e)
            }
        }
    }
    
    /**
     * 开始接收来自小车的数据
     */
    fun startReceiving() {
        if (isReceiving) return
        
        val s = socket
        if (s == null || s.isClosed) {
            Log.e(TAG, "Cannot start receiving: socket is null or closed")
            return
        }
        
        isReceiving = true
        coroutineScope.launch {
            try {
                val buffer = ByteArray(1024)
                
                while (isReceiving) {
                    val currentSocket = socket
                    if (currentSocket == null || currentSocket.isClosed) {
                        break
                    }
                    
                    val packet = DatagramPacket(buffer, buffer.size)
                    currentSocket.receive(packet)
                    val receivedData = String(
                        packet.data, 
                        0, 
                        packet.length, 
                        Charset.forName("UTF-8")
                    )
                    
                    // 在主线程更新UI
                    mainScope.launch {
                        onDataReceivedListener?.invoke(receivedData)
                    }
                    
                    Log.d(TAG, "Received data: $receivedData")
                }
            } catch (e: Exception) {
                if (isReceiving) {
                    Log.e(TAG, "Error receiving data", e)
                }
            } finally {
                isReceiving = false
            }
        }
    }
    
    /**
     * 设置数据接收监听器
     */
    fun setOnDataReceivedListener(listener: (String) -> Unit) {
        onDataReceivedListener = listener
    }
    
    // 连接状态
    private var isConnected = false
    
    // 连接状态监听器
    private var connectionStateListener: ((Boolean) -> Unit)? = null

    /**
     * 设置连接状态
     */
    fun setConnected(connected: Boolean) {
        if (isConnected != connected) {
            isConnected = connected
            // Notify listener on main thread
            mainScope.launch {
                connectionStateListener?.invoke(connected)
            }
        }
    }

    /**
     * 获取连接状态
     */
    fun isConnected(): Boolean {
        return isConnected
    }
    
    /**
     * 设置连接状态监听器
     */
    fun setOnConnectionStateListener(listener: (Boolean) -> Unit) {
        connectionStateListener = listener
        // Immediately notify current state
        listener(isConnected)
    }

    /**
     * 获取连接信息用于UI显示
     */
    fun getConnectionInfo(): String {
        return if (isConnected) {
            "已连接到小车: $CAR_IP:$CAR_PORT"
        } else {
            "未连接设备"
        }
    }
    
    /**
     * 测试连接 - 发送PING命令并等待PONG响应
     * @return 连接是否成功
     */
    fun testConnection(): Boolean {
        // 用独立临时 socket 收发,避免污染主 socket.soTimeout (与 startReceiving
        // 共享同一 socket 时,设 soTimeout 会让后台 receive loop 抛 SocketTimeoutException)
        var tempSocket: DatagramSocket? = null
        return try {
            val address = InetAddress.getByName(CAR_IP)
            val command = "PING"
            val buffer = command.toByteArray(Charset.forName("UTF-8"))
            val packet = DatagramPacket(buffer, buffer.size, address, CAR_PORT)

            tempSocket = DatagramSocket().apply { soTimeout = 2000 }
            // 发送PING命令
            tempSocket.send(packet)
            Log.d(TAG, "Sent test command: $command")

            // 等待响应（最多等待2秒）
            val responseBuffer = ByteArray(1024)
            val responsePacket = DatagramPacket(responseBuffer, responseBuffer.size)
            val startTime = System.currentTimeMillis()

            while (System.currentTimeMillis() - startTime < 2000) {
                tempSocket.receive(responsePacket)
                val responseData = String(
                    responsePacket.data,
                    0,
                    responsePacket.length,
                    Charset.forName("UTF-8")
                )

                // 检查响应是否为PONG
                if (responseData.trim() == "PONG") {
                    Log.d(TAG, "Received valid response: $responseData")
                    return true
                } else {
                    Log.d(TAG, "Received non-PONG response: $responseData")
                    // Continue waiting for PONG
                }
            }
            Log.d(TAG, "Timed out waiting for PONG")
            false
        } catch (e: Exception) {
            Log.e(TAG, "Failed to test connection", e)
            false
        } finally {
            tempSocket?.close()
        }
    }
}