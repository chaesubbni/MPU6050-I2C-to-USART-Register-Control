/*
 * MPU_6050_I2C.c
 *
 * Created: 2026-05-31 오전 11:46:33
 * Author : smart
 
 외부 풀업 저항이 달려 있음 -> 내부 풀업 저항 꺼야함.
 오픈 드레인 모드로 해야 함. 충돌 피할려고.
 SCL -> PC5핀 -> A5
 SDA -> PC4핀 -> A4
 INT -> INT0 -> D2 
 */ 
#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include <avr/interrupt.h>

#define MPU6050_ADDR_W 0xD0 // 슬레이브 주소 + Write (0x68 << 1 | 0)
#define MPU6050_ADDR_R 0xD1 // 슬레이브 주소 + Write (0x68 << 1 | 1) 
#define MPU6050_SMPRT_DIV 0x19
#define MPU6050_CONFIG 0x1A
#define MPU6050_INT_ENABLE 0x38
#define MPU6050_PWR_MGMT_1 0x6B
#define MPU6050_ACCEL_XH 0x3B

void TWI_Init(void){
	TWSR = 0x00; // 프리스케일러 1
	TWBR = 72;   // SCL 주기 100kHz로 설정
	TWCR = (1 << TWEN); // TWI 모듈 활성화
}

void TWI_Start(void){
	TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN); // 시작 신호 & TWI 활성화
	while(!((TWCR >> TWINT) & 0x01)){}
}

void TWI_Stop(void){
	TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN); // 정지 신호 & TWI 활성화
}

uint8_t TWI_Write(uint8_t data){
	TWDR = data; // 데이터 레지스터에 값 올리기
	TWCR = (1 << TWINT) | (1 << TWEN); // 통신 시작
	while(!((TWCR >> TWINT) & 0x01)){} // 데이터 전송 완료될때까지 대기
	return (TWSR & 0xF8);
}

uint8_t TWI_ReadACK(void){
	// 데이터를 읽고 다음 데이터를 또 받기 위해 ACK 전송
	TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
	while(!((TWCR >> TWINT) & 0x01)){}
	
	return TWDR;
}

uint8_t TWI_ReadNACK(void){
	TWCR = (1 << TWINT) | (1 << TWEN);
	while(!((TWCR >> TWINT) & 0x01)){}
	
	return TWDR;
}

void MPU6050_Write(uint8_t reg, uint8_t data){
	TWI_Start();
	TWI_Write(MPU6050_ADDR_W); // MPU6050 부르기
	TWI_Write(reg);  // 목적지 레지스터 접근하기
	TWI_Write(data); // 데이터 집어넣기
	TWI_Stop();
}

void MPU6050_Init(void){
	// MPU 센서 깨우기 및 MPU 센서 시스템 클럭 설정 (안정성 위해 자이로 x축 사용)
	MPU6050_Write(MPU6050_PWR_MGMT_1, 0x01);
	// DLPF 디지털 필터 켜기 - Gyroscope Output Rate가 1kHz로 설정됨.
	// 속도를 늦추고 싶으면 아래 샘플링 속도 조절 레지스터로 조절 가능함.
	MPU6050_Write(MPU6050_CONFIG, 0x03);
	// 샘플링 속도 조절 - 데이터 업데이트 속도. (시스템 클럭이 아님.)
	// Sample Rate = Gyroscope Output Rate / (1 + SMPLRT_DIV)
	// 0x04 넣었으니 1000 / 5 = 200Hz (5.0ms 주기)
	MPU6050_Write(MPU6050_SMPRT_DIV, 0x04);
	// 준비 완료 인터럽트 활성화
	MPU6050_Write(MPU6050_INT_ENABLE, 0x01);
}

// 6축 센서 데이터 한 번에 읽어와서 조립하기
void MPU6050_ReadBurst(int16_t* ax, int16_t* ay, int16_t* az, int16_t* gx, int16_t* gy, int16_t* gz){
	uint8_t buffer[14];
	
	// 읽을 레지스터 세팅
	TWI_Start();
	TWI_Write(MPU6050_ADDR_W); // mpu6050에 접근
	TWI_Write(MPU6050_ACCEL_XH); // 내부의 가속도 레지스터 접근
	
	// 본격적으로 수신 시작
	TWI_Start(); // 통신 끊지 않고 Repeated START 하기
	TWI_Write(MPU6050_ADDR_R); // Read 모드로 전환
	
	// 앞의 13바이트는 수신 후 ACK를 쏴서 다음 데이터를 계속 달라고 요구
	// MPU6050이 ACK를 받으면 MCU가 데이터 잘 받았구나. 다음 레지스터에 있는 값을 줄게.
	// 그래서 처음에 가속도 레지스터를 읽어가면 ACK 받을수록 점점 주소가 증가해서 결국 자이로레지스터까지 읽게 됩니다.
	for (uint8_t i = 0; i < 13; i++){
		buffer[i] = TWI_ReadACK(); // 1바이트 데이터를 받고 MCU가 ACK 신호를 보내기 때문에 MPU6050은 해당 ACK를 받고 레지스터 주소를 증가시켜 다시 데이터를 전송함.	
	}
	
	// 마지막 14바이트째는 NACK를 쏴서 센서에게 통신 끝을 알림
	buffer[13] = TWI_ReadNACK();
	TWI_Stop(); // 버스 해제
	
	// 데이터 조립 - 가속도, 자이로 레지스터는 16bit라서.
	*ax = (buffer[0] << 8) | buffer[1];
	*ay = (buffer[2] << 8) | buffer[3];
	*az = (buffer[4] << 8) | buffer[5];
	// buffer[6]과 buffer[7]은 온도 데이터
	*gx = (buffer[8] << 8) | buffer[9];
	*gy = (buffer[10] << 8) | buffer[11];
	*gz = (buffer[12] << 8) | buffer[13];
}

// USART 1바이트 송신
void USART_transmit(char data) {
	while (!(UCSR0A & (1 << UDRE0))); // 버퍼가 비워질 때까지 대기
	UDR0 = data;
}

// USART 문자열 송신
void USART_transmit_string(const char* str) {
	while (*str) {
		USART_transmit(*str++);
	}
}

// USART 부호 있는 정수 송신 (MPU6050의 음수 데이터 출력용!)
void USART_transmit_signed_number(int16_t num) {
	char buffer[10];
	int i = 0;
	
	// 음수일 경우 '-' 기호를 먼저 쏘고 양수로 변환
	if (num < 0) {
		USART_transmit('-');
		num = -num;
	}
	
	if (num == 0) {
		USART_transmit('0');
		return;
	}
	
	while (num > 0) {
		buffer[i++] = (num % 10) + '0';
		num /= 10;
	}
	
	// 버퍼에 담긴 숫자를 역순으로 전송
	for (int j = i - 1; j >= 0; j--) {
		USART_transmit(buffer[j]);
	}
}

// USART 초기화 (9600bps, 8N1)
void USART_Init(void) {
	UBRR0H = 0;
	UBRR0L = 103;
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
	
	// 이번에는 PC로 보내기만 할 거니까 수신(RXEN0)은 끄고 송신(TXEN0)만 켭니다.
	UCSR0B = (1 << TXEN0);
}

volatile uint8_t data_ready_flag = 0;
int16_t ax, ay, az, gx, gy, gz;

ISR(INT0_vect){
	data_ready_flag = 1;	
}

int main(void)
{
	TWI_Init();
	MPU6050_Init();
	USART_Init(); // USART 초기화 추가!
	
	// 인터럽트 0핀 활성화.
	PORTD &= ~(1 << PORTD2); // 내부 풀업 저항 해제
	DDRD &= ~(1 << PORTD2); // 입력 모드
	EICRA |= (1 << ISC01) | (1 << ISC00); // Rising Edge 설정
	EIMSK |= (1 << INT0); // 인터럽트 마스크 해제
	
	// 모든 초기화가 끝났으니 전역 인터럽트 활성화
	SREG |= (1 << 7);
	
	while (1) {
		if (data_ready_flag) {
			data_ready_flag = 0;

			// 14바이트 버스트 리드 (가속도 6바이트 + 온도 2바이트 + 자이로 6바이트 전원 수확)
			MPU6050_ReadBurst(&ax, &ay, &az, &gx, &gy, &gz);

			// 1. 가속도 센서값 시리얼 모니터로 송출
			USART_transmit_string("Accel X: "); USART_transmit_signed_number(ax);
			USART_transmit_string(" | Y: ");    USART_transmit_signed_number(ay);
			USART_transmit_string(" | Z: ");    USART_transmit_signed_number(az);
			
			// 시각적 구분을 위한 센터 구분선
			USART_transmit_string("  ||  ");

			// 2. 자이로 센서값 시리얼 모니터로 송출 
			USART_transmit_string("Gyro X: ");  USART_transmit_signed_number(gx);
			USART_transmit_string(" | Y: ");    USART_transmit_signed_number(gy);
			USART_transmit_string(" | Z: ");    USART_transmit_signed_number(gz);
			
			USART_transmit_string("\r\n");
			
			_delay_ms(100);
		}
	}
}

