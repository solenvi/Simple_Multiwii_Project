# Simple_Multiwii_Project

  I assume no responsibility for any issues that may arise from the use of this code. Please use it for reference purposes only.
  
  Multiwii 코드를 가능한 최대로 버그없이 단순화 시켜 정리한 Quad Copter 코드.
  
  Gyro와 ACC 만 사용.
  이 코드는 MPU6050_tockn 과 PPM 라이브러리가 포함되어야 정상 작동함.
  
  Stable Code, only for Arduino Nano, MPU-6050, RadioLink R8FM PPM Rx & T8S PPM Tx,
  1306 BLDC Motor, 15A 4-in-1 ESC, 3S LiPo, 3045 Prop in QuadX Frame.

## 파일

| 파일 | 설명 |
|---|---|
| `MultiWii_Test_5_FB15.ino` | 기존 안정 버전 |
| `MultiWii_Test_5_FB15_v2.ino` | 코드 정리, 버그 수정, 상보필터 재작성 버전 ( **비행 시험 완료** ) |

## MultiWii_Test_5_FB15_v2.ino

> 비행 시험을 통과한 코드.
> Arduino IDE 에서 열면 같은 이름의 폴더를 만들라고 묻는데, 확인을 누르면 됨.

### 버그 수정
- 모터 값이 하나라도 음수가 되면 4개 모터가 모두 최대 출력이 되던 문제 ( `uint16_t` 비교 )
- Yaw 스틱을 크게 움직이면 16비트 오버플로로 P 값 부호가 뒤집히던 문제
- 조종기 신호를 받기 전에 잘못된 메모리 값을 읽어 시동이 걸릴 수 있던 문제
- 약 71분마다 `micros()` 가 넘칠 때 조종기 입력이 멈출 수 있던 문제
- Throttle 최소 및 시동 전 상태에서 I 값이 쌓여 경사 이륙하던 문제

### 동작 변경
- PPM 신호가 1초 이상 끊기면 시동 꺼짐 ( 비행 중이면 추락 )
- SOT ( AUX2 / CH6 ) 는 스위치를 OFF -> ON 으로 바꿀 때만 시동. 켜 둔 상태에서도 스틱으로 시동 끄기 가능
- 상보필터를 실제 기울기 ( 0.1도 단위 ) 계산으로 재작성. 루프 시간 ( dt ) 사용, Roll / Pitch 축 매핑 수정
- Angle Mode : 기울기 오차 -> 목표 각속도 -> Acro 와 같은 각속도 PID. `PLEVEL`, `ILEVEL` 제거
- Angle Mode 스틱 최대 시 30도 기울기 ( `ANGLE_MAX` )

### 제거한 코드
- 배터리 부족 시 강제 착륙 ( 실제로 작동하지 않았음, LED 경고는 유지 )
- SOT 의 Throttle 서서히 증가 ( 실제로 작동하지 않았음 )
- 사용되지 않던 기존 ACC 캘리브레이션, 변수, 주석 처리된 코드

### 조작
| 동작 | 스틱 ( 0.4초 유지 ) |
|---|---|
| 시동 | Throttle 최소 + YAW 오른쪽 |
| 시동 끄기 | Throttle 최소 + YAW 왼쪽 |
| Gyro 캘리브레이션 | 시동 전, Throttle 최소 + YAW 왼쪽 + PITCH 아래 |
| ACC 수평 보정 ( EEPROM 저장 ) | 시동 전, 기체를 수평에 두고 Throttle 최대 + YAW 왼쪽 + PITCH 아래 |
| SOT 이륙 | AUX2 ( CH6 ) OFF -> ON |
| 비행 모드 | AUX1 ( CH5 ) ON : Angle,  OFF : Acro |

### 비행 전 확인
1. ACC 수평 보정을 한 번 실행 ( LED 5회 깜박이면 저장됨 )
2. 프로펠러를 제거하고 Angle Mode 에서 기체를 오른쪽으로 기울였을 때 오른쪽 모터가 빨라지는지 확인. 반대면 비행 금지
3. 수평 복귀 속도는 `LEVEL_P` ( 기본 30 ) 로 조정. 느리면 올리고, 흔들리면 내림. ACC 진동이 심하면 `ACC_TAU` 를 늘림
