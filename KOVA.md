# KOVA 판다 (kovapilot-panda)

commaai/panda를 kovapilot용으로 가른 것. 바탕: kovapilot `panda` 하위 판 `5e8131ec`.
판다 안전 코드(무엇을 보내도 되는지)는 그대로 opendbc(`opendbc/safety`)에 있고, 여기는 펌웨어만 고친다.

## 맡아 둔 프레임 보내기 (`kova/blinker-sync`)
- 왜: 현대·기아 CAN-FD 자동 깜빡이. 차 쪽 버스(버스 0)의 주차 장치가 SPAS2 `0x16A`를 20ms마다 보내고, 깜빡이 장치도 버스 0에 있다.
  콤마가 보낸 우리 `0x16A`는 대부분 버스에 못 나갔다(7ba 652~657초: 246개 중 39개, 그동안 판다 거절이 초당 100쯤 늘어남).
  지금 opendbc는 '순정 뒤 10ms 안·순정 카운터+1'일 때만 내보내는데, 콤마→판다 사이 시간 때문에 이 창을 자주 놓치는 것으로 본다(어느 조건에 걸렸는지는 기록으로 못 가림).
- 어떻게(carrot 판다와 같은 방식): 안전 코드가 콤마 프레임을 받아들이면서 '맡아 둠'이라 하면 판다는 바로 보내지 않고,
  순정 프레임이 들어온 그 순간 안전 코드가 돌려주는 프레임을 같은 버스로 바로 보낸다.
  - `board/drivers/can_common.h` `can_send`: TX 훅이 받아들인 뒤 `safety_tx_kept()`가 참이면 큐에 넣지 않음(거절로도 안 돌려줌).
  - `board/drivers/can_common.h` `can_send_kept_after_rx`, `board/drivers/fdcan.h` 받기: RX 훅 바로 뒤 `safety_rx_tx_hook()`가 돌려준 프레임을 받은 버스로 보냄.
  - (kova_drivefix_1201) 판다는 맡아 둔 프레임의 id·버스를 적어 두고(`can_kept_rx`, 4칸), 받은 프레임이 그 id·버스일 때만 `safety_rx_tx_hook()`를 부른다.
    전에는 받은 프레임마다(초당 약 4,800개, 안전 상태 두 벌) 불러 인터럽트가 느려졌고, 12/01 15:44:02(rlog 7c2--1) 카메라 쪽 버스 보내기 줄이
    넘쳐 25초 동안 콤마 프레임이 못 나갔다(조향·크루즈 고장). 안전 코드는 같은 id·같은 버스로 받은 프레임 뒤에만 내보내므로 동작은 같다.
- 켜지는 조건: opendbc `safety.h`가 `SAFETY_KEEP_TX_HOOKS`를 정의하고 두 함수를 줄 때만 들어간다. 옛 opendbc(`5f920b0a`, `6a6f8b3f`)에는 없어서 그대로 구우면 옛 판다와 똑같이 동작한다.
  opendbc feature/adas-longitudinal-activation `6a6f8b3f` 다음 판(kova_pandablink_go_1201)부터 두 훅이 있고, 현대 CAN-FD SPAS1/SPAS2 깜빡이 프레임만 맡아 둔다.
- 시험용 `tests/libpanda/panda.c`(`LIBPANDA_FAKE_KEEP`, `libpanda_keep.so`): opendbc에 진짜 훅이 있으면 그 이름을 바꿔 두고 가짜 훅을 쓴다(진짜 훅과 이름이 겹치면 빌드가 깨짐). `libpanda.so`는 진짜 훅을 쓴다.
- opendbc에 필요한 것(이 저장소 밖):
  - `#define SAFETY_KEEP_TX_HOOKS`
  - `bool safety_tx_kept(const CANPacket_t *msg);` TX 훅이 받아들인 바로 뒤 불림. 참이면 안전 코드가 그 프레임을 맡아 둠.
  - `bool safety_rx_tx_hook(const CANPacket_t *msg, CANPacket_t *to_send);` 맡아 둔 프레임과 같은 id·같은 버스로 받은 프레임의 RX 훅 바로 뒤 불림(그 프레임마다 한 번, 다시 맡길 때까지). 참이면 `to_send`를 지금 보냄(TX 훅 다시 안 거침).
  - 둘 다 안전 상태 두 벌(A/B) 규칙을 따라야 함.

## Kept host frames (English)
A safety mode may accept a host frame and keep it; the firmware then sends what the safety mode's `safety_rx_tx_hook`
returns right behind the received frame, on the same bus (carrot panda `fdcan.h` 274~279, `can_common.h` 355~360).
The firmware asks that hook only for a received frame with the id and bus of a kept frame (kova_drivefix_1201: asking it for
every received frame slowed the CAN interrupts until a TX queue overflowed).
Only built when opendbc's `safety.h` defines `SAFETY_KEEP_TX_HOOKS` (opendbc after `6a6f8b3f`); with an older opendbc nothing
changes. The test library `libpanda_keep.so` renames the real hooks and uses its stand-in ones.
