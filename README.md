# VLM-Based Autonomous Mobile Robot

VLM 기반 자율주행을 활용한 캠퍼스 도서 배송·반납 모바일 로봇 제작

## Project Overview

기존 무인 도서 반납 시스템은 설치 위치와 운영 환경에 따른 공간적 제약이 있다. 본 프로젝트에서는 캠퍼스 내 도서 배송·반납 서비스를 제공하는 실외 자율주행 모바일 로봇을 제작하고, YOLO 기반 객체 탐지와 VLM(Vision-Language Model) 기반 상황 판단을 결합하여 자율주행 및 도서 검수 기능을 구현하였다.
<div align="center">

| 항목 | 내용 |
| --- | --- |
| 프로젝트 | 캠퍼스 도서 배송·반납 모바일 로봇 개발 |
| 개발 기간 | 2026.02 ~ 2026.12 |
| 개발 형태 | 5인 팀 프로젝트 |

</div>

## Tech Stack
<div align="center">

| 구분 | 기술 및 개발 환경 |
| --- | --- |
| Hardware | NVIDIA Jetson Orin Nano, STM32, Motor Driver |
| Programming | C, Python |
| Communication | CAN, Ethernet |
| Computer Vision | YOLO, SmolVLM |
| Mechanical | Fusion 360, 3D Printing |

</div>

## System Overview

Jetson Orin Nano 2대를 활용하여 YOLO 기반 실시간 객체 탐지와 VLM 기반 상황 판단을 분리하고, STM32 2대를 통해 조향 및 서비스 구동부를 제어하도록 구성하였다. Jetson 간 Ethernet 통신으로 영상과 데이터를 공유하고, Jetson·STM32·모터드라이버 간 CAN 통신을 통해 주행 및 서비스 제어 시스템을 연동하였다.
<p align="center">
  <img src="assets/framework.png" width="80%">
</p>

## Detailed Implementation

- 자율주행 인지 시스템: YOLO 기반 주행 가능 영역 및 주변 객체 탐지, VLM 기반 보행자·접근 차량 위험도 판단 및 주행 판단 연동
- VLM 모델 최적화: Jetson 환경에서 모델별 추론 설정에 따른 감지 정확도와 추론 시간을 비교하여 SmolVLM 기반 최적 설정 선정
- 경로 추종 시스템: OpenStreetMap 기반 실외 경로 설정 및 GPS·IMU·엔코더 데이터를 활용한 위치·자세 추정과 경로 보정
- 통신 인터페이스: Jetson·STM32·모터드라이버 간 CAN 통신 규격 설계 및 Ethernet 기반 영상 스트리밍과 카메라 전환 구현
- 도서 배송·반납 시스템: VLM 기반 도서 검수, 바코드 식별, 사용자 인증 및 대출·반납 확인증 출력 기능 구현
- 웹 연동 시스템: 도서 대출·반납 신청, 서비스 상태 확인 및 서버·데이터베이스 연동
- 하드웨어 설계: Fusion 360 기반 차체 및 부품 배치 설계, 2륜 구조에서 4륜 구조로 개선하고 브라켓과 하우징 제작
<p align="center">
  <img src="assets/robot.png" width="40%">
</p>

## Achievements

- 3종 VLM과 16개 추론 설정을 조합한 총 7,200회 벤치마크를 통해 최적 모델을 선정하고, 감지 정확도 100% 및 평균 추론 시간 0.68초 달성
- 체계 요구사항 분석 및 PBS(Product Breakdown Structure), WBS(Work Breakdown Structure)를 활용한 시스템 구성 및 개발 업무 정의
- 이기종 제어기 간 CAN 통신 인터페이스 설계 및 ICD(Interface Control Document) 문서화
- YOLO·VLM 기반 인지 시스템과 주행 제어 및 도서 배송·반납 시스템 통합 검증
- 2026 한국정보기술학회 하계종합학술대회 논문 발표 및 우수논문상(금상) 수상
    - [VLM 기반 자율주행을 활용한 캠퍼스 도서 배송·반납 모바일 로봇 제작](assets/paper.pdf)
