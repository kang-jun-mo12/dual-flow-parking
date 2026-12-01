# 벤치마크 96회 주행 영상

날씨 same에서 최종 시스템이 주행한 96회입니다. 실제 주행 기록(`frames.json`, `meta.json`)을 위에서 내려다본 그림으로 다시 그렸습니다. 영상 안의 글자는 영어입니다.

- 차 색: 초록은 주차 주행(parking mode), 파랑은 회피 주행(avoidance mode)입니다. 주황·보라·빨강은 후보 동작 안전 필터가 다른 후보를 고르거나 정지시킨 순간입니다.
- 시뮬레이터에 기록된 실제 차와 실제 보행자의 움직임만 그렸습니다. 시스템이 인식한 결과는 표시하지 않습니다.
- 빨간 원은 보행자입니다. 보행자는 장면을 떠나지 않고, 직선을 다 걸으면 주차장 바깥쪽으로 계속 걸어 나갑니다(화면 밖으로 나갈 수 있습니다).
- 회색 선은 차가 지나온 경로, 갈색은 정적 장애물, 회색 상자는 주차 차량, 초록 점선은 목표 칸입니다.
- 아래 막대는 시간에 따라 누가 운전했는지 보여 줍니다.

전체 성공 96/96. 파일 이름은 `결과_사례_slot칸번호_n에피소드번호.gif`입니다(예: `success_27.4s_obstacle_slot16_n00.gif`).

## 측면 통과 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n01 · 칸 16 | 성공 29.0 s | <img src="success_29.0s_side-passing_slot16_n01.gif" width="420"> |
| n10 · 칸 18 | 성공 30.6 s | <img src="success_30.6s_side-passing_slot18_n10.gif" width="420"> |
| n15 · 칸 20 | 성공 49.8 s | <img src="success_49.8s_side-passing_slot20_n15.gif" width="420"> |
| n20 · 칸 22 | 성공 49.8 s | <img src="success_49.8s_side-passing_slot22_n20.gif" width="420"> |
| n25 · 칸 24 | 성공 25.8 s | <img src="success_25.8s_side-passing_slot24_n25.gif" width="420"> |
| n34 · 칸 26 | 성공 45.0 s | <img src="success_45.0s_side-passing_slot26_n34.gif" width="420"> |
| n39 · 칸 28 | 성공 46.6 s | <img src="success_46.6s_side-passing_slot28_n39.gif" width="420"> |
| n44 · 칸 30 | 성공 22.6 s | <img src="success_22.6s_side-passing_slot30_n44.gif" width="420"> |
| n49 · 칸 32 | 성공 21.0 s | <img src="success_21.0s_side-passing_slot32_n49.gif" width="420"> |
| n58 · 칸 34 | 성공 21.0 s | <img src="success_21.0s_side-passing_slot34_n58.gif" width="420"> |
| n63 · 칸 36 | 성공 30.6 s | <img src="success_30.6s_side-passing_slot36_n63.gif" width="420"> |
| n68 · 칸 38 | 성공 21.0 s | <img src="success_21.0s_side-passing_slot38_n68.gif" width="420"> |
| n73 · 칸 40 | 성공 19.4 s | <img src="success_19.4s_side-passing_slot40_n73.gif" width="420"> |
| n82 · 칸 42 | 성공 32.2 s | <img src="success_32.2s_side-passing_slot42_n82.gif" width="420"> |
| n87 · 칸 44 | 성공 41.8 s | <img src="success_41.8s_side-passing_slot44_n87.gif" width="420"> |
| n92 · 칸 46 | 성공 17.8 s | <img src="success_17.8s_side-passing_slot46_n92.gif" width="420"> |

## 횡단 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n02 · 칸 16 | 성공 27.4 s | <img src="success_27.4s_crossing_slot16_n02.gif" width="420"> |
| n07 · 칸 18 | 성공 30.6 s | <img src="success_30.6s_crossing_slot18_n07.gif" width="420"> |
| n16 · 칸 20 | 성공 29.0 s | <img src="success_29.0s_crossing_slot20_n16.gif" width="420"> |
| n21 · 칸 22 | 성공 25.8 s | <img src="success_25.8s_crossing_slot22_n21.gif" width="420"> |
| n26 · 칸 24 | 성공 29.0 s | <img src="success_29.0s_crossing_slot24_n26.gif" width="420"> |
| n31 · 칸 26 | 성공 29.0 s | <img src="success_29.0s_crossing_slot26_n31.gif" width="420"> |
| n40 · 칸 28 | 성공 25.8 s | <img src="success_25.8s_crossing_slot28_n40.gif" width="420"> |
| n45 · 칸 30 | 성공 27.4 s | <img src="success_27.4s_crossing_slot30_n45.gif" width="420"> |
| n50 · 칸 32 | 성공 29.0 s | <img src="success_29.0s_crossing_slot32_n50.gif" width="420"> |
| n55 · 칸 34 | 성공 27.4 s | <img src="success_27.4s_crossing_slot34_n55.gif" width="420"> |
| n64 · 칸 36 | 성공 30.6 s | <img src="success_30.6s_crossing_slot36_n64.gif" width="420"> |
| n69 · 칸 38 | 성공 38.6 s | <img src="success_38.6s_crossing_slot38_n69.gif" width="420"> |
| n74 · 칸 40 | 성공 21.0 s | <img src="success_21.0s_crossing_slot40_n74.gif" width="420"> |
| n79 · 칸 42 | 성공 29.0 s | <img src="success_29.0s_crossing_slot42_n79.gif" width="420"> |
| n88 · 칸 44 | 성공 24.2 s | <img src="success_24.2s_crossing_slot44_n88.gif" width="420"> |
| n93 · 칸 46 | 성공 33.8 s | <img src="success_33.8s_crossing_slot46_n93.gif" width="420"> |

## 정면 접근 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n03 · 칸 16 | 성공 29.0 s | <img src="success_29.0s_head-on_slot16_n03.gif" width="420"> |
| n08 · 칸 18 | 성공 37.0 s | <img src="success_37.0s_head-on_slot18_n08.gif" width="420"> |
| n13 · 칸 20 | 성공 35.4 s | <img src="success_35.4s_head-on_slot20_n13.gif" width="420"> |
| n22 · 칸 22 | 성공 37.0 s | <img src="success_37.0s_head-on_slot22_n22.gif" width="420"> |
| n27 · 칸 24 | 성공 38.6 s | <img src="success_38.6s_head-on_slot24_n27.gif" width="420"> |
| n32 · 칸 26 | 성공 43.4 s | <img src="success_43.4s_head-on_slot26_n32.gif" width="420"> |
| n37 · 칸 28 | 성공 40.2 s | <img src="success_40.2s_head-on_slot28_n37.gif" width="420"> |
| n43 · 칸 30 | 성공 51.4 s | <img src="success_51.4s_head-on_slot30_n43.gif" width="420"> |
| n51 · 칸 32 | 성공 29.0 s | <img src="success_29.0s_head-on_slot32_n51.gif" width="420"> |
| n56 · 칸 34 | 성공 33.8 s | <img src="success_33.8s_head-on_slot34_n56.gif" width="420"> |
| n61 · 칸 36 | 성공 41.8 s | <img src="success_41.8s_head-on_slot36_n61.gif" width="420"> |
| n70 · 칸 38 | 성공 53.0 s | <img src="success_53.0s_head-on_slot38_n70.gif" width="420"> |
| n75 · 칸 40 | 성공 40.2 s | <img src="success_40.2s_head-on_slot40_n75.gif" width="420"> |
| n80 · 칸 42 | 성공 46.6 s | <img src="success_46.6s_head-on_slot42_n80.gif" width="420"> |
| n85 · 칸 44 | 성공 30.6 s | <img src="success_30.6s_head-on_slot44_n85.gif" width="420"> |
| n91 · 칸 46 | 성공 30.6 s | <img src="success_30.6s_head-on_slot46_n91.gif" width="420"> |

## 후방 접근 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n04 · 칸 16 | 성공 37.0 s | <img src="success_37.0s_from-behind_slot16_n04.gif" width="420"> |
| n09 · 칸 18 | 성공 40.2 s | <img src="success_40.2s_from-behind_slot18_n09.gif" width="420"> |
| n14 · 칸 20 | 성공 38.6 s | <img src="success_38.6s_from-behind_slot20_n14.gif" width="420"> |
| n19 · 칸 22 | 성공 46.6 s | <img src="success_46.6s_from-behind_slot22_n19.gif" width="420"> |
| n28 · 칸 24 | 성공 48.2 s | <img src="success_48.2s_from-behind_slot24_n28.gif" width="420"> |
| n33 · 칸 26 | 성공 56.2 s | <img src="success_56.2s_from-behind_slot26_n33.gif" width="420"> |
| n38 · 칸 28 | 성공 41.8 s | <img src="success_41.8s_from-behind_slot28_n38.gif" width="420"> |
| n46 · 칸 30 | 성공 38.6 s | <img src="success_38.6s_from-behind_slot30_n46.gif" width="420"> |
| n52 · 칸 32 | 성공 35.4 s | <img src="success_35.4s_from-behind_slot32_n52.gif" width="420"> |
| n57 · 칸 34 | 성공 46.6 s | <img src="success_46.6s_from-behind_slot34_n57.gif" width="420"> |
| n62 · 칸 36 | 성공 46.6 s | <img src="success_46.6s_from-behind_slot36_n62.gif" width="420"> |
| n67 · 칸 38 | 성공 45.0 s | <img src="success_45.0s_from-behind_slot38_n67.gif" width="420"> |
| n76 · 칸 40 | 성공 46.6 s | <img src="success_46.6s_from-behind_slot40_n76.gif" width="420"> |
| n81 · 칸 42 | 성공 45.0 s | <img src="success_45.0s_from-behind_slot42_n81.gif" width="420"> |
| n86 · 칸 44 | 성공 49.8 s | <img src="success_49.8s_from-behind_slot44_n86.gif" width="420"> |
| n94 · 칸 46 | 성공 57.8 s | <img src="success_57.8s_from-behind_slot46_n94.gif" width="420"> |

## 정적 장애물 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n00 · 칸 16 | 성공 27.4 s | <img src="success_27.4s_obstacle_slot16_n00.gif" width="420"> |
| n11 · 칸 18 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot18_n11.gif" width="420"> |
| n12 · 칸 20 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot20_n12.gif" width="420"> |
| n23 · 칸 22 | 성공 40.2 s | <img src="success_40.2s_obstacle_slot22_n23.gif" width="420"> |
| n24 · 칸 24 | 성공 37.0 s | <img src="success_37.0s_obstacle_slot24_n24.gif" width="420"> |
| n35 · 칸 26 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot26_n35.gif" width="420"> |
| n36 · 칸 28 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot28_n36.gif" width="420"> |
| n47 · 칸 30 | 성공 27.4 s | <img src="success_27.4s_obstacle_slot30_n47.gif" width="420"> |
| n48 · 칸 32 | 성공 30.6 s | <img src="success_30.6s_obstacle_slot32_n48.gif" width="420"> |
| n59 · 칸 34 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot34_n59.gif" width="420"> |
| n60 · 칸 36 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot36_n60.gif" width="420"> |
| n71 · 칸 38 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot38_n71.gif" width="420"> |
| n72 · 칸 40 | 성공 32.2 s | <img src="success_32.2s_obstacle_slot40_n72.gif" width="420"> |
| n83 · 칸 42 | 성공 29.0 s | <img src="success_29.0s_obstacle_slot42_n83.gif" width="420"> |
| n84 · 칸 44 | 성공 37.0 s | <img src="success_37.0s_obstacle_slot44_n84.gif" width="420"> |
| n95 · 칸 46 | 성공 38.6 s | <img src="success_38.6s_obstacle_slot46_n95.gif" width="420"> |

## 정적 장애물 + 횡단 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n05 · 칸 16 | 성공 54.6 s | <img src="success_54.6s_obstacle%2Bcrossing_slot16_n05.gif" width="420"> |
| n06 · 칸 18 | 성공 40.2 s | <img src="success_40.2s_obstacle%2Bcrossing_slot18_n06.gif" width="420"> |
| n17 · 칸 20 | 성공 37.0 s | <img src="success_37.0s_obstacle%2Bcrossing_slot20_n17.gif" width="420"> |
| n18 · 칸 22 | 성공 37.0 s | <img src="success_37.0s_obstacle%2Bcrossing_slot22_n18.gif" width="420"> |
| n29 · 칸 24 | 성공 38.6 s | <img src="success_38.6s_obstacle%2Bcrossing_slot24_n29.gif" width="420"> |
| n30 · 칸 26 | 성공 30.6 s | <img src="success_30.6s_obstacle%2Bcrossing_slot26_n30.gif" width="420"> |
| n41 · 칸 28 | 성공 35.4 s | <img src="success_35.4s_obstacle%2Bcrossing_slot28_n41.gif" width="420"> |
| n42 · 칸 30 | 성공 35.4 s | <img src="success_35.4s_obstacle%2Bcrossing_slot30_n42.gif" width="420"> |
| n53 · 칸 32 | 성공 37.0 s | <img src="success_37.0s_obstacle%2Bcrossing_slot32_n53.gif" width="420"> |
| n54 · 칸 34 | 성공 62.6 s | <img src="success_62.6s_obstacle%2Bcrossing_slot34_n54.gif" width="420"> |
| n65 · 칸 36 | 성공 46.6 s | <img src="success_46.6s_obstacle%2Bcrossing_slot36_n65.gif" width="420"> |
| n66 · 칸 38 | 성공 35.4 s | <img src="success_35.4s_obstacle%2Bcrossing_slot38_n66.gif" width="420"> |
| n77 · 칸 40 | 성공 40.2 s | <img src="success_40.2s_obstacle%2Bcrossing_slot40_n77.gif" width="420"> |
| n78 · 칸 42 | 성공 37.0 s | <img src="success_37.0s_obstacle%2Bcrossing_slot42_n78.gif" width="420"> |
| n89 · 칸 44 | 성공 49.8 s | <img src="success_49.8s_obstacle%2Bcrossing_slot44_n89.gif" width="420"> |
| n90 · 칸 46 | 성공 38.6 s | <img src="success_38.6s_obstacle%2Bcrossing_slot46_n90.gif" width="420"> |
