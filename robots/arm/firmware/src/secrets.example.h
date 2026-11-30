#pragma once

// 이 파일을 같은 폴더에 secrets.h로 복사해 값을 채운다.
// secrets.h는 .gitignore에 있으므로 커밋되지 않는다.

namespace secrets {

constexpr char kWifiSsid[] = "your-ssid";
constexpr char kWifiPassword[] = "your-password";

}  // namespace secrets
