# 벤치마크 96회 주행 영상

날씨 same에서 최종 시스템이 주행한 96회입니다. 실제 주행 기록(`frames.json`, `meta.json`)을 위에서 내려다본 그림으로 다시 그렸습니다.

- 차 색: 초록은 주차 주행, 파랑은 회피 주행입니다. 주황·보라·빨강은 후보 동작 안전 필터가 다른 후보를 고르거나 정지시킨 순간입니다.
- 빨간 원은 실제 보행자, 주황 x와 화살표는 카메라로 인식한 보행자와 속도, 갈색은 정적 장애물, 회색은 주차 차량, 초록 점선은 목표 칸입니다.
- 아래 막대는 시간에 따라 누가 운전했는지 보여 줍니다.

전체 성공 94/96. 파일 이름은 `결과_사례_칸번호_에피소드번호.gif`입니다.

## 측면 통과 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n01 · 칸 16 | 성공 21.0 s | <img src="%EC%84%B1%EA%B3%B5_21.0%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B816_n01.gif" width="420"> |
| n10 · 칸 18 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B818_n10.gif" width="420"> |
| n15 · 칸 20 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B820_n15.gif" width="420"> |
| n20 · 칸 22 | 성공 53.0 s | <img src="%EC%84%B1%EA%B3%B5_53.0%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B822_n20.gif" width="420"> |
| n25 · 칸 24 | 성공 21.0 s | <img src="%EC%84%B1%EA%B3%B5_21.0%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B824_n25.gif" width="420"> |
| n34 · 칸 26 | 성공 43.4 s | <img src="%EC%84%B1%EA%B3%B5_43.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B826_n34.gif" width="420"> |
| n39 · 칸 28 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B828_n39.gif" width="420"> |
| n44 · 칸 30 | 성공 22.6 s | <img src="%EC%84%B1%EA%B3%B5_22.6%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B830_n44.gif" width="420"> |
| n49 · 칸 32 | 성공 21.0 s | <img src="%EC%84%B1%EA%B3%B5_21.0%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B832_n49.gif" width="420"> |
| n58 · 칸 34 | 성공 21.0 s | <img src="%EC%84%B1%EA%B3%B5_21.0%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B834_n58.gif" width="420"> |
| n63 · 칸 36 | 성공 33.8 s | <img src="%EC%84%B1%EA%B3%B5_33.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B836_n63.gif" width="420"> |
| n68 · 칸 38 | 성공 19.4 s | <img src="%EC%84%B1%EA%B3%B5_19.4%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B838_n68.gif" width="420"> |
| n73 · 칸 40 | 성공 24.2 s | <img src="%EC%84%B1%EA%B3%B5_24.2%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B840_n73.gif" width="420"> |
| n82 · 칸 42 | 성공 32.2 s | <img src="%EC%84%B1%EA%B3%B5_32.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B842_n82.gif" width="420"> |
| n87 · 칸 44 | 성공 41.8 s | <img src="%EC%84%B1%EA%B3%B5_41.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B844_n87.gif" width="420"> |
| n92 · 칸 46 | 성공 17.8 s | <img src="%EC%84%B1%EA%B3%B5_17.8%EC%B4%88_%EC%B8%A1%EB%A9%B4%ED%86%B5%EA%B3%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B846_n92.gif" width="420"> |

## 횡단 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n02 · 칸 16 | 성공 22.6 s | <img src="%EC%84%B1%EA%B3%B5_22.6%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B816_n02.gif" width="420"> |
| n07 · 칸 18 | 성공 25.8 s | <img src="%EC%84%B1%EA%B3%B5_25.8%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B818_n07.gif" width="420"> |
| n16 · 칸 20 | 성공 25.8 s | <img src="%EC%84%B1%EA%B3%B5_25.8%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B820_n16.gif" width="420"> |
| n21 · 칸 22 | 성공 24.2 s | <img src="%EC%84%B1%EA%B3%B5_24.2%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B822_n21.gif" width="420"> |
| n26 · 칸 24 | 성공 24.2 s | <img src="%EC%84%B1%EA%B3%B5_24.2%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B824_n26.gif" width="420"> |
| n31 · 칸 26 | 성공 27.4 s | <img src="%EC%84%B1%EA%B3%B5_27.4%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B826_n31.gif" width="420"> |
| n40 · 칸 28 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B828_n40.gif" width="420"> |
| n45 · 칸 30 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B830_n45.gif" width="420"> |
| n50 · 칸 32 | 성공 24.2 s | <img src="%EC%84%B1%EA%B3%B5_24.2%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B832_n50.gif" width="420"> |
| n55 · 칸 34 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B834_n55.gif" width="420"> |
| n64 · 칸 36 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B836_n64.gif" width="420"> |
| n69 · 칸 38 | 성공 22.6 s | <img src="%EC%84%B1%EA%B3%B5_22.6%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B838_n69.gif" width="420"> |
| n74 · 칸 40 | 성공 22.6 s | <img src="%EC%84%B1%EA%B3%B5_22.6%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B840_n74.gif" width="420"> |
| n79 · 칸 42 | 성공 25.8 s | <img src="%EC%84%B1%EA%B3%B5_25.8%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B842_n79.gif" width="420"> |
| n88 · 칸 44 | 성공 27.4 s | <img src="%EC%84%B1%EA%B3%B5_27.4%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B844_n88.gif" width="420"> |
| n93 · 칸 46 | 성공 22.6 s | <img src="%EC%84%B1%EA%B3%B5_22.6%EC%B4%88_%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B846_n93.gif" width="420"> |

## 정면 접근 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n03 · 칸 16 | 성공 24.2 s | <img src="%EC%84%B1%EA%B3%B5_24.2%EC%B4%88_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B816_n03.gif" width="420"> |
| n08 · 칸 18 | 성공 37.0 s | <img src="%EC%84%B1%EA%B3%B5_37.0%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B818_n08.gif" width="420"> |
| n13 · 칸 20 | 성공 35.4 s | <img src="%EC%84%B1%EA%B3%B5_35.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B820_n13.gif" width="420"> |
| n22 · 칸 22 | 성공 32.2 s | <img src="%EC%84%B1%EA%B3%B5_32.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B822_n22.gif" width="420"> |
| n27 · 칸 24 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B824_n27.gif" width="420"> |
| n32 · 칸 26 | 성공 46.6 s | <img src="%EC%84%B1%EA%B3%B5_46.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B826_n32.gif" width="420"> |
| n37 · 칸 28 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B828_n37.gif" width="420"> |
| n43 · 칸 30 | 성공 43.4 s | <img src="%EC%84%B1%EA%B3%B5_43.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B830_n43.gif" width="420"> |
| n51 · 칸 32 | 성공 27.4 s | <img src="%EC%84%B1%EA%B3%B5_27.4%EC%B4%88_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B832_n51.gif" width="420"> |
| n56 · 칸 34 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B834_n56.gif" width="420"> |
| n61 · 칸 36 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B836_n61.gif" width="420"> |
| n70 · 칸 38 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B838_n70.gif" width="420"> |
| n75 · 칸 40 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B840_n75.gif" width="420"> |
| n80 · 칸 42 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B842_n80.gif" width="420"> |
| n85 · 칸 44 | 성공 33.8 s | <img src="%EC%84%B1%EA%B3%B5_33.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B844_n85.gif" width="420"> |
| n91 · 칸 46 | 성공 35.4 s | <img src="%EC%84%B1%EA%B3%B5_35.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EB%A9%B4%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B846_n91.gif" width="420"> |

## 후방 접근 보행자 (14/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n04 · 칸 16 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B816_n04.gif" width="420"> |
| n09 · 칸 18 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B818_n09.gif" width="420"> |
| n14 · 칸 20 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B820_n14.gif" width="420"> |
| n19 · 칸 22 | 성공 48.2 s | <img src="%EC%84%B1%EA%B3%B5_48.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B822_n19.gif" width="420"> |
| n28 · 칸 24 | 성공 49.8 s | <img src="%EC%84%B1%EA%B3%B5_49.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B824_n28.gif" width="420"> |
| n33 · 칸 26 | 성공 43.4 s | <img src="%EC%84%B1%EA%B3%B5_43.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B826_n33.gif" width="420"> |
| n38 · 칸 28 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B828_n38.gif" width="420"> |
| n46 · 칸 30 | 성공 48.2 s | <img src="%EC%84%B1%EA%B3%B5_48.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B830_n46.gif" width="420"> |
| n52 · 칸 32 | 실패: 충돌 (차 정지 중) | <img src="%EC%8B%A4%ED%8C%A8_%EB%B3%B4%ED%96%89%EC%9E%90%EC%99%80%EC%B6%A9%EB%8F%8C%28%EC%B0%A8%EC%A0%95%EC%A7%80%EC%A4%91%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B832_n52.gif" width="420"> |
| n57 · 칸 34 | 실패: 충돌 (차 정지 중) | <img src="%EC%8B%A4%ED%8C%A8_%EB%B3%B4%ED%96%89%EC%9E%90%EC%99%80%EC%B6%A9%EB%8F%8C%28%EC%B0%A8%EC%A0%95%EC%A7%80%EC%A4%91%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B834_n57.gif" width="420"> |
| n62 · 칸 36 | 성공 43.4 s | <img src="%EC%84%B1%EA%B3%B5_43.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B836_n62.gif" width="420"> |
| n67 · 칸 38 | 성공 41.8 s | <img src="%EC%84%B1%EA%B3%B5_41.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B838_n67.gif" width="420"> |
| n76 · 칸 40 | 성공 51.4 s | <img src="%EC%84%B1%EA%B3%B5_51.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B840_n76.gif" width="420"> |
| n81 · 칸 42 | 성공 46.6 s | <img src="%EC%84%B1%EA%B3%B5_46.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B842_n81.gif" width="420"> |
| n86 · 칸 44 | 성공 49.8 s | <img src="%EC%84%B1%EA%B3%B5_49.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B844_n86.gif" width="420"> |
| n94 · 칸 46 | 성공 57.8 s | <img src="%EC%84%B1%EA%B3%B5_57.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%ED%9B%84%EB%B0%A9%EC%A0%91%EA%B7%BC%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B846_n94.gif" width="420"> |

## 정적 장애물 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n00 · 칸 16 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B816_n00.gif" width="420"> |
| n11 · 칸 18 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B818_n11.gif" width="420"> |
| n12 · 칸 20 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B820_n12.gif" width="420"> |
| n23 · 칸 22 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B822_n23.gif" width="420"> |
| n24 · 칸 24 | 성공 37.0 s | <img src="%EC%84%B1%EA%B3%B5_37.0%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B824_n24.gif" width="420"> |
| n35 · 칸 26 | 성공 27.4 s | <img src="%EC%84%B1%EA%B3%B5_27.4%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B826_n35.gif" width="420"> |
| n36 · 칸 28 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B828_n36.gif" width="420"> |
| n47 · 칸 30 | 성공 27.4 s | <img src="%EC%84%B1%EA%B3%B5_27.4%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B830_n47.gif" width="420"> |
| n48 · 칸 32 | 성공 37.0 s | <img src="%EC%84%B1%EA%B3%B5_37.0%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B832_n48.gif" width="420"> |
| n59 · 칸 34 | 성공 27.4 s | <img src="%EC%84%B1%EA%B3%B5_27.4%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B834_n59.gif" width="420"> |
| n60 · 칸 36 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B836_n60.gif" width="420"> |
| n71 · 칸 38 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B838_n71.gif" width="420"> |
| n72 · 칸 40 | 성공 27.4 s | <img src="%EC%84%B1%EA%B3%B5_27.4%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B840_n72.gif" width="420"> |
| n83 · 칸 42 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B842_n83.gif" width="420"> |
| n84 · 칸 44 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B844_n84.gif" width="420"> |
| n95 · 칸 46 | 성공 38.6 s | <img src="%EC%84%B1%EA%B3%B5_38.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC_%EC%B9%B846_n95.gif" width="420"> |

## 정적 장애물 + 횡단 보행자 (16/16)

| 에피소드 | 결과 | 영상 |
|---|---|---|
| n05 · 칸 16 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B816_n05.gif" width="420"> |
| n06 · 칸 18 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B818_n06.gif" width="420"> |
| n17 · 칸 20 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B820_n17.gif" width="420"> |
| n18 · 칸 22 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B822_n18.gif" width="420"> |
| n29 · 칸 24 | 성공 32.2 s | <img src="%EC%84%B1%EA%B3%B5_32.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B824_n29.gif" width="420"> |
| n30 · 칸 26 | 성공 46.6 s | <img src="%EC%84%B1%EA%B3%B5_46.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B826_n30.gif" width="420"> |
| n41 · 칸 28 | 성공 41.8 s | <img src="%EC%84%B1%EA%B3%B5_41.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B828_n41.gif" width="420"> |
| n42 · 칸 30 | 성공 40.2 s | <img src="%EC%84%B1%EA%B3%B5_40.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B830_n42.gif" width="420"> |
| n53 · 칸 32 | 성공 45.0 s | <img src="%EC%84%B1%EA%B3%B5_45.0%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B832_n53.gif" width="420"> |
| n54 · 칸 34 | 성공 43.4 s | <img src="%EC%84%B1%EA%B3%B5_43.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B834_n54.gif" width="420"> |
| n65 · 칸 36 | 성공 33.8 s | <img src="%EC%84%B1%EA%B3%B5_33.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B836_n65.gif" width="420"> |
| n66 · 칸 38 | 성공 35.4 s | <img src="%EC%84%B1%EA%B3%B5_35.4%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B838_n66.gif" width="420"> |
| n77 · 칸 40 | 성공 41.8 s | <img src="%EC%84%B1%EA%B3%B5_41.8%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B840_n77.gif" width="420"> |
| n78 · 칸 42 | 성공 32.2 s | <img src="%EC%84%B1%EA%B3%B5_32.2%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B842_n78.gif" width="420"> |
| n89 · 칸 44 | 성공 30.6 s | <img src="%EC%84%B1%EA%B3%B5_30.6%EC%B4%88%2830%EC%B4%88%EC%B4%88%EA%B3%BC%29_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B844_n89.gif" width="420"> |
| n90 · 칸 46 | 성공 29.0 s | <img src="%EC%84%B1%EA%B3%B5_29.0%EC%B4%88_%EC%A0%95%EC%A0%81%EC%9E%A5%EC%95%A0%EB%AC%BC%2B%ED%9A%A1%EB%8B%A8%EB%B3%B4%ED%96%89%EC%9E%90_%EC%B9%B846_n90.gif" width="420"> |
