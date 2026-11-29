package app.boboc.dure.dashboard.robot

import org.springframework.web.bind.annotation.GetMapping
import org.springframework.web.bind.annotation.RequestMapping
import org.springframework.web.bind.annotation.RestController

@RestController
@RequestMapping("/api/v1/robots")
class RobotController {

    // 지금은 빈 목록. 실제 로봇 목록은 이후 MQTT로 받은 제어 서버(control-server) 상태에서 채운다.
    @GetMapping
    suspend fun list(): List<Any> = emptyList()
}
