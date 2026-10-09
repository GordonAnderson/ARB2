#ifndef ARDUINOPIN_H
#define ARDUINOPIN_H

#include <inttypes.h>

#ifdef ARDUINO_ARCH_SAM
// ARB2 (Arduino Due, SAM3X8E) port: the CPLD JTAG lines are on raw PIO pins
// that are not in the Due variant pin table, so the pin lookups are routed to
// application supplied hooks (see ARB2 src/Hardware.cpp). The pin numbers
// passed to the library are indexes into the application's pin table.
#include <Arduino.h>

#define GPIO_BIT_TYPE  uint32_t
#define GPIO_PORT_TYPE Pio *

GPIO_BIT_TYPE  mydigitalPinToBitMask(uint8_t pin);
GPIO_PORT_TYPE mydigitalPinToPort(uint8_t pin);
void           mypinMode(GPIO_BIT_TYPE ulPin, uint8_t m);

class ArduinoPin
{
private:
	GPIO_BIT_TYPE m_bit;
	GPIO_PORT_TYPE m_port;
	uint8_t m_pin;
	uint8_t m_mode;

protected:
	GPIO_BIT_TYPE getBit() const { return m_bit; }
	GPIO_PORT_TYPE port() const { return m_port; }

public:
	ArduinoPin(uint8_t pin, uint8_t mode)
	: m_bit(mydigitalPinToBitMask(pin))
	, m_port(mydigitalPinToPort(pin))
	, m_pin(pin)
	, m_mode(mode)
	{
		mypinMode(pin, mode);
	}
	~ArduinoPin() {}

	uint8_t pin() const { return m_pin; }

	uint8_t mode() const { return m_mode; }
};

class ArduinoInputPin : public ArduinoPin
{
public:
	ArduinoInputPin(uint8_t pin) : ArduinoPin(pin, INPUT_PULLUP) {}
	~ArduinoInputPin() {}

	uint8_t read() const { return (port()->PIO_PDSR & getBit()) != 0; }
};

class ArduinoOutputPin : public ArduinoPin
{
public:
	ArduinoOutputPin(uint8_t pin) : ArduinoPin(pin, OUTPUT) {}
	~ArduinoOutputPin() {}

	void clr() const { port()->PIO_CODR = getBit(); }
	void set() const { port()->PIO_SODR = getBit(); }
};

#else // ARDUINO_ARCH_SAM

class ArduinoPin
{
private:
	uint8_t m_bit;
	uint8_t m_port;

	void setBit(uint8_t n) { m_bit = n; }
	void setPort(uint8_t n) { m_port = n; }

	uint8_t m_pin;
	uint8_t m_mode;

protected:
	uint8_t getBit() const { return m_bit; }
	uint8_t port() const { return m_port; }

public:
	ArduinoPin(uint8_t pin, uint8_t mode);
	~ArduinoPin() {}

	uint8_t pin() const { return m_pin; }

	uint8_t mode() const { return m_mode; }
};

#ifdef ARDUINO_ARCH_AVR
#define GPIO_REGISTER_TYPE uint8_t
#elif defined ARDUINO_ARCH_ESP8266
#define GPIO_REGISTER_TYPE uint32_t
#elif defined ARDUINO_ARCH_ESP32
#define GPIO_REGISTER_TYPE uint32_t
#elif defined ARDUINO_ARCH_RENESAS
#define GPIO_REGISTER_TYPE uint16_t
#else
#define GPIO_REGISTER_TYPE uint8_t
#endif

class ArduinoInputPin : public ArduinoPin
{
private:
	const volatile GPIO_REGISTER_TYPE *m_in;

	const volatile GPIO_REGISTER_TYPE *in() const { return m_in; }

public:
	ArduinoInputPin(uint8_t pin);
	~ArduinoInputPin() {}

	uint8_t read() const { return *in() & getBit(); }
};

class ArduinoOutputPin : public ArduinoPin
{
private:
	volatile GPIO_REGISTER_TYPE *m_out;

	volatile GPIO_REGISTER_TYPE *out() const { return m_out; }

public:
	ArduinoOutputPin(uint8_t pin);
	~ArduinoOutputPin() {}

	void clr() const { *out() &= ~getBit(); }
	void set() const { *out() |= getBit(); }
};

#endif // ARDUINO_ARCH_SAM

#endif // ARDUINOPIN_H
