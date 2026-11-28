#pragma once

// 가속도(G)로 로봇의 앞뒤 기울기 각도(도)를 구한다. 계산할 수 없으면 NAN.
// TODO(SCRUM-347): 사용자가 직접 작성한다.
float tiltFromAccel(float ax, float ay, float az);
