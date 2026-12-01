# 테더링 두 개로 원격조종 이중화 (설계안)

휴대폰 테더링 두 개를 동시에 사용한다. 원격조종 메시지를 두 경로로 똑같이 보내고, 받는 쪽은 먼저 도착한 것을 사용한다. 한 경로가 멈춰도 다른 경로의 사본이 이미 와 있으므로 끊김이 없다.

이 문서는 설계안이다. 코드는 아직 바꾸지 않았다. 아래 측정 도구(`tools/dual_link/`)만 더했다.

## 1. 왜 Zenoh의 다중 링크로는 부족한가

Zenoh는 한 세션이 같은 상대에게 링크를 여러 개 여는 것이 가능하다(`transport/unicast/max_links`). 지금 `tierlink_edge`가 서버와 TCP, UDP를 하나씩 여는 것도 이 기능이다. 하지만 메시지 하나는 링크 하나로만 간다. 그 링크가 소리 없이 멈추면(테더링이 끊겼지만 소켓은 열려 있는 상태) lease(1000 ms)가 지나 링크를 버릴 때까지 그 링크로 보낸 메시지를 잃는다.

### 측정

`tools/dual_link/`로 쟀다. localhost에서 차량 router와 서버 router 사이에 프록시 두 개(`freeze_proxy.py`)를 배치하고, 두 프록시를 각각 테더링 하나로 본다. 프록시는 파일 하나가 생기면 소켓을 연 채로 아무것도 넘기지 않는다. 테더링이 멈춘 상태다.

- 50 Hz, 100 B 메시지를 best-effort 키(UDP, 이동 명령과 같다)와 reliable 키(TCP, 무장과 정지와 같다)로 보낸다.
- 두 경로가 10 s 동안 살아 있다가 하나가 멈춘다. 모두 20 s다.
- `tierlink::make_config`의 설정(lease 1000 ms, keep_alive 4)을 그대로 사용한다.

| 방식 | 멈춘 경로 | 실행 | 잃은 메시지 (best-effort / reliable) | 가장 긴 공백 (best-effort / reliable) |
| --- | --- | --- | --- | --- |
| 다중 링크: 세션 하나가 두 경로에 TCP와 UDP를 연다 | a | 5번 | 0~41 / 0~46 | 20~844 / 20~944 ms |
| 다중 링크 | b | 4번 | 0~41 / 0~46 | 20~843 / 20~944 ms |
| 복제: 경로마다 세션 하나, 메시지마다 두 세션으로 보낸다 | a | 4번 | 0 / 0 | 20~24 / 20~24 ms |
| 복제 | b | 1번 | 0 / 0 | 20 / 20 ms |

- 다중 링크에서는 실행마다 Zenoh가 스트림을 어느 경로에 실을지가 달랐다. 멈춘 경로가 그 스트림을 싣고 있었으면 0.82~0.94 s 동안 메시지 40~46개를 잃었다. 싣고 있지 않았으면 잃지 않았다.
- 차량의 watchdog은 250 ms다. 0.8 s 공백이면 차가 선다.
- 복제에서는 한 경로가 멈춰도 공백이 보내는 주기(20 ms)를 넘지 않았다. 두 경로가 모두 살아 있는 동안에는 받는 쪽에 사본이 323개 더 왔다.

```bash
B=<dual_link을 빌드한 곳>
g++ -O2 -std=c++17 -DZENOHCXX_ZENOHC -DZ_FEATURE_UNSTABLE_API -I include \
  -I /opt/ros/jazzy/opt/zenoh_cpp_vendor/include tools/dual_link/dual_link.cpp \
  -L install/tierlink/lib -ltierlink -L /opt/ros/jazzy/opt/zenoh_cpp_vendor/lib -lzenohc -o $B/dual_link
setsid -w tools/dual_link/run.sh multilink a $B/dual_link   # 또는 duplicate, b. 지금 폴더에 out_*.txt를 쓴다
python3 tools/dual_link/summary.py out_*.txt
```

## 2. 선택지

| 선택지 | 하는 일 | 장점 | 단점 |
| --- | --- | --- | --- |
| A. Zenoh 다중 링크 | `tierlink_edge`가 두 테더링에 TCP, UDP를 연다 | 설정만 바꾼다 | 위 측정처럼 한 경로가 멈추면 최대 약 0.9 s를 잃는다. 이중화가 아니라 대체(failover)다 |
| B. tierlink에서 복제 | 경로마다 Zenoh 세션을 따로 사용하고, 송신 시 두 세션으로 보내고, 수신 시 순번으로 사본을 버린다 | 위 측정처럼 끊김이 없다. 테더링마다 TCP와 UDP 나누기(3.1절)를 그대로 사용한다. 루트 권한이 필요 없다 | tierlink, teleop_epoch, 관제(Rust)를 고친다. teleop 등급의 데이터 사용량이 두 배다 |
| C. Zenoh 아래의 복제 터널 | 차량과 서버에 TUN 장치를 설정하고, IP 패킷마다 두 테더링으로 보내고, 받는 쪽은 터널 순번으로 사본을 버린다 | 위의 코드를 고치지 않는다. 모든 트래픽이 이중화된다 | 차량과 서버 양쪽에 루트 권한(TUN)과 상시 프로세스가 필요하다. monitor 등급까지 두 배가 된다. 이 장치에서는 루트 권한이 없어 테스트가 불가능했다 |

B를 제안한다. 끊김이 없는 것을 측정으로 확인했고, 이중화할 등급(teleop)만 고르는 것이 가능하다.

## 3. B의 구성

```
차량                                                        서버                관제
+----------------------------------------+
| teleop_video  --+-- 세션 1 --> edge_a --|== 테더링 A ==>|                   |
|                 +-- 세션 2 --> edge_b --|== 테더링 B ==>| zenohd ---------> | Receiver: 순번으로
| teleop_control --+- 세션 1 --> edge_a   |               |                   |   사본을 버린다
|                  +- 세션 2 --> edge_b   |               |                   |
| fleet_telemetry ---- 세션 1 --> edge_a  |               |                   |
+----------------------------------------+
```

- `tierlink_edge`를 테더링마다 하나씩 시작한다(`edge_a`, `edge_b`). 둘은 서로 연결하지 않는다. 연결하면 Zenoh가 경로 하나만 골라 사본이 사라진다.
- teleop 등급의 프로세스는 edge마다 세션을 하나씩 연다. monitor 등급은 지금처럼 하나만 사용한다.
- 서버의 zenohd는 두 edge를 다른 노드로 보므로 두 사본을 모두 관제에 넘긴다. 위 측정의 복제 방식이 이 상황이다.

### 고칠 곳

| 위치 | 바꿀 것 |
| --- | --- |
| `Uplink` (`zenoh_link.cpp`) | 세션 목록을 받아 같은 header와 payload를 모든 세션의 publisher로 보낸다. ack는 경로마다 따로 오므로 순번마다 처음 온 ack만 센다. 그렇지 않으면 ack된 양이 두 배로 읽힌다 |
| `Receiver` (C++ 서버, Rust `wire`) | `Reassembler`는 이미 끝낸 item과 그보다 오래된 item의 조각을 버린다. 그래서 사본은 대부분 걸러진다. 처음 온 사본으로 이미 끝난 item의 조각이 늦게 와도 버려지는지, ack를 사본마다 보내도 되는지 확인한다 |
| `ControlPublisher`, `ControlSubscriber` | 송신 시 두 세션으로 보낸다. 받는 쪽은 teleop_epoch의 guard가 이미 순번이 늘지 않는 이동 명령을 버린다(`cmd.sequence <= last_sequence_`). 그래서 이동 명령은 먼저 온 사본만 사용된다. 무장 요청, 정지, 비상정지가 두 번 와도 같은 결과인지 확인한다 |
| `teleop_video`, `teleop_control` | 세션을 edge 수만큼 연다. endpoint 목록을 파라미터로 받는다 |
| 링크 관리자 | 경로마다 대역을 따로 추정하고, 영상 비트레이트는 더 좁은 경로에 맞춘다. 한 경로가 끊긴 동안에는 남은 경로에 맞춘다 |
| 관제 (Rust) | 관제가 보내는 이동 명령도 두 경로로 가야 한다. 관제는 서버에 연결되므로, 서버에서 차량으로 가는 방향은 서버의 zenohd가 두 edge에 모두 전달한다. 관제 쪽 세션은 그대로 유지한다 |

### 확인하지 못한 것

- 테더링 인터페이스마다 연결을 묶는 방법. Zenoh endpoint에 인터페이스나 출발 주소를 지정하는 옵션이 이 버전(zenoh_cpp_vendor)에 있는지 확인하지 못했다. 없으면 리눅스 정책 라우팅(출발 주소마다 다른 경로)으로 묶어야 하고, 이것은 차량에서 루트 권한으로 한 번 설정한다.
- 실제 휴대폰 두 대. 이 Jetson의 `usb0`, `usb1`은 USB 장치 모드 인터페이스이고 휴대폰 테더링이 아니다. 측정은 localhost의 프록시로만 했다.
- 두 휴대폰이 같은 통신사, 같은 기지국이면 함께 끊길 가능성이 있다. 다른 통신사를 사용하는 것이 이중화의 전제다.
