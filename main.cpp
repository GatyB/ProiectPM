#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdlib.h>

// CONFIGURARE LCD PE I2C

// Adresa modulului I2C al LCD-ului. De obicei este 0x27 sau 0x3F.
#define LCD_ADDR 0x27

// Frecventa dorita pentru comunicatia I2C: 100 kHz.
#define I2C_FREQ 100000UL

// Biti folositi de modulul PCF8574 pentru LCD.
#define LCD_RS 0x01 // Selectie registru: 0 = comanda, 1 = caracter
#define LCD_EN 0x04 // Enable pentru LCD
#define LCD_BL 0x08 // Backlight LCD pornit

// CONFIGURARE PINI

// LED bicolor cu masa comuna.
// PD5 si PD6 sunt alese deoarece pot fi controlate prin PWM cu Timer0.
#define GREEN_LED PD5 // D5 = PD5 = OC0B
#define RED_LED PD6 // D6 = PD6 = OC0A

// Butoane.
// Butoanele folosesc rezistente pull-up interne.
// Asta inseamna: neapasat = HIGH, apasat = LOW.
#define BTN1 PD2 // D2 = spin
#define BTN2 PD3 // D3 = reset
#define BTN3 PD4 // D4 = scade miza
#define BTN4 PD7 // D7 = creste miza

// Buzzer activ.
// Pentru buzzer activ este suficient sa punem pinul pe HIGH ca sa sune.
#define BUZZER PB0 // D8

// CONFIGURARE JOC

// Jocul are 3 linii si 5 caractere pe fiecare linie.
#define ROWS 3
#define COLS 5

// Numarul initial de credite.
#define START_CREDITS 500UL

// Valorile posibile ale mizei.
const uint16_t bet_values[] = {1, 5, 10, 20, 50, 100};
#define BET_COUNT 6

// Starea curenta a jocului.
uint32_t credits = START_CREDITS;
uint8_t bet_index = 2; // valoarea implicita este bet_values[2] = 10

// Matricea de caractere afisata pe LCD.
// COLS + 1 este folosit pentru terminatorul de sir '\0'.
char grid[ROWS][COLS + 1];

// Starea generatorului pseudo-aleator.
uint32_t rng_state = 2463534242UL;

// LED PWM PE TIMER0

void led_pwm_init(void)
{
    // Setam pinii LED-urilor ca iesiri.
    DDRD |= (1 << GREEN_LED) | (1 << RED_LED);

    // Configuram Timer0 in Fast PWM 8-bit.

    // OC0A = PD6 = D6 -> LED rosu
    // OC0B = PD5 = D5 -> LED verde

    // PWM-ul ne permite sa modificam luminozitatea LED-urilor,
    // nu doar sa le aprindem sau sa le stingem.
    TCCR0A = (1 << COM0A1) | (1 << COM0B1) |
             (1 << WGM01)  | (1 << WGM00);

    // Prescaler = 64.
    // Frecventa PWM este aproximativ 976 Hz la F_CPU = 16 MHz.
    TCCR0B = (1 << CS01) | (1 << CS00);

    // Initial ambele LED-uri sunt stinse.
    OCR0A = 0;
    OCR0B = 0;
}

void red_set(uint8_t brightness)
{
    // OCR0A controleaza duty cycle-ul pentru LED-ul rosu.
    // 0 = stins, 255 = luminozitate maxima.
    OCR0A = brightness;
}

void green_set(uint8_t brightness)
{
    // OCR0B controleaza duty cycle-ul pentru LED-ul verde.
    // 0 = stins, 255 = luminozitate maxima.
    OCR0B = brightness;
}

void leds_off(void)
{
    // Stingem ambele canale PWM.
    OCR0A = 0;
    OCR0B = 0;
}

// BUTOANE CU INTRERUPERI SI DEBOUNCING

// Masca pentru toti pinii de butoane de pe PORTD.
#define BTN_MASK ((1 << BTN1) | (1 << BTN2) | (1 << BTN3) | (1 << BTN4))

// Evenimente software pentru fiecare buton.
// ISR-ul seteaza aceste flag-uri, iar main-ul le consuma.
#define BTN1_EVENT 0x01
#define BTN2_EVENT 0x02
#define BTN3_EVENT 0x04
#define BTN4_EVENT 0x08

// Ideea de debouncing:

// Cand se schimba starea unui buton, se declanseaza PCINT2_vect.
// In PCINT2_vect nu decidem imediat ca butonul a fost apasat, deoarece contactul mecanic poate sa "sara".
// Timer2 ruleaza la fiecare 1 ms.
// Dupa o schimbare, Timer2 verifica daca starea ramane identica timp de DEBOUNCE_MS milisecunde.
// Doar dupa ce starea este stabila, acceptam apasarea.
// Evenimentul este generat doar la tranzitia stabila HIGH -> LOW.
#define DEBOUNCE_MS 40

// Contor global de milisecunde, incrementat de Timer2.
volatile uint32_t system_ms = 0;

// Aici sunt salvate evenimentele de butoane detectate corect.
volatile uint8_t button_events = 0;

// Pentru butoane cu pull-up:
// bit 1 = buton neapasat
// bit 0 = buton apasat
volatile uint8_t debounced_button_state = BTN_MASK;
volatile uint8_t last_sampled_button_state = BTN_MASK;
volatile uint8_t debounce_counter = 0;
volatile uint8_t debounce_active = 0;

void debounce_timer_init(void)
{
    // Timer2 este configurat in mod CTC.
    // Vrem o intrerupere la fiecare 1 ms.

    // F_CPU = 16 MHz
    // Prescaler = 64
    // Tick timer = 4 us
    // OCR2A = 249 inseamna 250 tick-uri, adica 1 ms.
    TCCR2A = (1 << WGM21);
    TCCR2B = (1 << CS22);
    OCR2A = 249;
    TCNT2 = 0;

    // Activam intreruperea de comparare pentru Timer2.
    TIMSK2 |= (1 << OCIE2A);
}

static void add_button_events_from_falling_edges(uint8_t falling_edges)
{
    // Daca un bit apare in falling_edges, inseamna ca acel buton a trecut stabil din HIGH in LOW, deci a fost apasat.
    if (falling_edges & (1 << BTN1))
    {
        button_events |= BTN1_EVENT;
    }

    if (falling_edges & (1 << BTN2))
    {
        button_events |= BTN2_EVENT;
    }

    if (falling_edges & (1 << BTN3))
    {
        button_events |= BTN3_EVENT;
    }

    if (falling_edges & (1 << BTN4))
    {
        button_events |= BTN4_EVENT;
    }
}

ISR(TIMER2_COMPA_vect)
{
    // Aceasta intrerupere ruleaza la fiecare 1 ms.
    system_ms++;

    // Daca nu avem o schimbare de buton in curs, nu facem nimic.
    if (!debounce_active)
    {
        return;
    }

    // Citim starea curenta a butoanelor.
    uint8_t current_state = PIND & BTN_MASK;

    if (current_state != last_sampled_button_state)
    {
        // Starea inca se modifica, deci probabil butonul inca face bounce.
        // Salvam noua stare citita si resetam contorul de stabilitate.
        last_sampled_button_state = current_state;
        debounce_counter = 0;
        return;
    }

    // Starea a ramas la fel in acest milisecund, deci crestem contorul.
    if (debounce_counter < DEBOUNCE_MS)
    {
        debounce_counter++;
    }

    if (debounce_counter >= DEBOUNCE_MS)
    {
        // Starea a ramas stabila suficient timp.
        // Acum o acceptam ca stare reala.

        // Deoarece butoanele sunt active-low:
        // vechiul bit stabil = 1 si noul bit stabil = 0 inseamna apasare
        // vechiul bit stabil = 0 si noul bit stabil = 1 inseamna eliberare
        uint8_t falling_edges = debounced_button_state & (~current_state) & BTN_MASK;

        add_button_events_from_falling_edges(falling_edges);

        // Salvam noua stare stabila si oprim procesul de debounce.
        debounced_button_state = current_state;
        debounce_counter = 0;
        debounce_active = 0;
    }
}

ISR(PCINT2_vect)
{
    // Aceasta intrerupere apare cand se schimba un pin de pe PORTD
    // pentru care am activat Pin Change Interrupt.

    // Important:
    // Nu tratam direct apasarea aici.
    // Doar pornim/restartam procesul de debouncing.
    last_sampled_button_state = PIND & BTN_MASK;
    debounce_counter = 0;
    debounce_active = 1;
}

void buttons_init(void)
{
    // Setam butoanele ca intrari.
    DDRD &= ~BTN_MASK;

    // Activam rezistentele pull-up interne.
    // Din cauza pull-up-ului: apasat = LOW, neapasat = HIGH.
    PORTD |= BTN_MASK;

    // Salvam starea initiala a butoanelor.
    debounced_button_state = PIND & BTN_MASK;
    last_sampled_button_state = debounced_button_state;
    debounce_counter = 0;
    debounce_active = 0;
    button_events = 0;

    // Activam Pin Change Interrupt pentru PORTD pe ATmega328P.

    // PD2 = PCINT18
    // PD3 = PCINT19
    // PD4 = PCINT20
    // PD7 = PCINT23
    PCICR  |= (1 << PCIE2);
    PCMSK2 |= (1 << PCINT18) | (1 << PCINT19) |
              (1 << PCINT20) | (1 << PCINT23);

    // Stergem un eventual flag vechi de intrerupere.
    PCIFR |= (1 << PCIF2);
}

uint8_t button_event(uint8_t button_pin)
{
    // Functia returneaza 1 o singura data pentru o apasare valida.
    // Dupa ce evenimentul este citit, el este sters.
    uint8_t event_flag = 0;

    if (button_pin == BTN1)
    {
        event_flag = BTN1_EVENT;
    }
    else if (button_pin == BTN2)
    {
        event_flag = BTN2_EVENT;
    }
    else if (button_pin == BTN3)
    {
        event_flag = BTN3_EVENT;
    }
    else if (button_pin == BTN4)
    {
        event_flag = BTN4_EVENT;
    }
    else
    {
        return 0;
    }

    uint8_t event_happened = 0;

    // button_events este modificata si in ISR, si in main.
    // De aceea facem citire + stergere atomic: salvam SREG, oprim intreruperile, lucram cu variabila, apoi restauram SREG.
    uint8_t old_sreg = SREG;
    cli();

    if (button_events & event_flag)
    {
        button_events &= ~event_flag;
        event_happened = 1;
    }

    SREG = old_sreg;

    return event_happened;
}

uint8_t check_win_stop_buttons(void)
{
    // Aceasta functie este folosita in timpul animatiei de castig.
    // BTN1 inseamna spin din nou.
    // BTN2 inseamna reset.
    if (button_event(BTN1))
    {
        return 1;
    }

    if (button_event(BTN2))
    {
        return 2;
    }

    return 0;
}

// BUZZER

void buzzer_init(void)
{
    // Setam pinul buzzerului ca iesire si il pornim stins.
    DDRB |= (1 << BUZZER);
    PORTB &= ~(1 << BUZZER);
}

void buzzer_on(void)
{
    // Pentru buzzer activ, HIGH porneste sunetul.
    PORTB |= (1 << BUZZER);
}

void buzzer_off(void)
{
    // LOW opreste sunetul.
    PORTB &= ~(1 << BUZZER);
}

void buzzer_beep(uint16_t duration_ms)
{
    // Pornim buzzerul pentru durata primita ca parametru.
    buzzer_on();

    while (duration_ms > 0)
    {
        _delay_ms(1);
        duration_ms--;
    }

    buzzer_off();
}

void buzzer_win_sound(void)
{
    // Sunet scurt in mai multe trepte pentru castig.
    buzzer_beep(80);
    _delay_ms(60);

    buzzer_beep(80);
    _delay_ms(60);

    buzzer_beep(150);
    _delay_ms(80);

    buzzer_beep(250);
}

void buzzer_error_sound(void)
{
    // Sunet mai lung pentru eroare, de exemplu credite insuficiente.
    buzzer_beep(300);
}

// I2C / TWI

void i2c_init(void)
{
    // Pe ATmega328P:
    // A4 = PC4 = SDA
    // A5 = PC5 = SCL

    // Pinii sunt lasati ca intrari cu pull-up.
    // Magistrala I2C are nevoie de linii trase in sus.
    DDRC &= ~((1 << PC4) | (1 << PC5));
    PORTC |= (1 << PC4) | (1 << PC5);

    // Prescaler TWI = 1.
    TWSR = 0x00;

    // Calculam TWBR pentru frecventa I2C dorita.
    TWBR = ((F_CPU / I2C_FREQ) - 16) / 2;

    // Activam modulul TWI/I2C.
    TWCR = (1 << TWEN);
}

void i2c_start(void)
{
    // Trimitem conditia START pe magistrala I2C.
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);

    // Asteptam pana cand operatia este terminata.
    while (!(TWCR & (1 << TWINT)));
}

void i2c_write(uint8_t data)
{
    // Punem byte-ul in registrul de date TWI.
    TWDR = data;

    // Pornim transmiterea byte-ului.
    TWCR = (1 << TWINT) | (1 << TWEN);

    // Asteptam finalizarea transmiterii.
    while (!(TWCR & (1 << TWINT)));
}

void i2c_stop(void)
{
    // Trimitem conditia STOP pe magistrala I2C.
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);

    _delay_us(20);
}

void pcf8574_write(uint8_t data)
{
    // Trimitem un byte catre modulul PCF8574 al LCD-ului.
    // Adaugam LCD_BL ca sa mentinem backlight-ul aprins.
    i2c_start();
    i2c_write(LCD_ADDR << 1);
    i2c_write(data | LCD_BL);
    i2c_stop();
}

// FUNCTII LCD

void lcd_pulse_enable(uint8_t data)
{
    // LCD-ul preia datele cand semnalul EN face tranzitia.
    // De aceea ridicam EN, asteptam putin, apoi il coboram.
    pcf8574_write(data | LCD_EN);
    _delay_us(10);

    pcf8574_write(data & ~LCD_EN);
    _delay_us(200);
}

void lcd_send_nibble(uint8_t nibble, uint8_t rs)
{
    // LCD-ul este folosit in mod 4-bit.
    // Un nibble inseamna 4 biti.
    // rs = 0 -> trimitem comanda
    // rs = 1 -> trimitem caracter de afisat
    uint8_t data = nibble & 0xF0;

    if (rs)
    {
        data |= LCD_RS;
    }

    pcf8574_write(data);
    lcd_pulse_enable(data);
}

void lcd_send_byte(uint8_t value, uint8_t rs)
{
    // In mod 4-bit, un byte se trimite in doua parti:
    // prima data cei 4 biti superiori, apoi cei 4 biti inferiori.
    lcd_send_nibble(value & 0xF0, rs);
    lcd_send_nibble((value << 4) & 0xF0, rs);
}

void lcd_command(uint8_t command)
{
    // Trimitem o comanda catre LCD. rs = 0.
    lcd_send_byte(command, 0);

    // Unele comenzi, cum ar fi clear si home, au nevoie de mai mult timp.
    if (command == 0x01 || command == 0x02)
    {
        _delay_ms(2);
    }
    else
    {
        _delay_us(100);
    }
}

void lcd_data(uint8_t data)
{
    // Trimitem un caracter catre LCD. rs = 1.
    lcd_send_byte(data, 1);
    _delay_us(100);
}

void lcd_init(void)
{
    // Secventa de initializare pentru LCD compatibil HD44780 folosit in mod 4-bit prin adaptor I2C.
    _delay_ms(100);

    pcf8574_write(0x00);
    _delay_ms(50);

    // Secventa speciala de pornire pentru modul 4-bit.
    lcd_send_nibble(0x30, 0);
    _delay_ms(5);

    lcd_send_nibble(0x30, 0);
    _delay_ms(5);

    lcd_send_nibble(0x30, 0);
    _delay_ms(5);

    lcd_send_nibble(0x20, 0);
    _delay_ms(5);

    // Configurare LCD.
    lcd_command(0x28); // mod 4-bit, compatibil cu LCD 20x4
    lcd_command(0x08); // display off
    lcd_command(0x01); // clear display
    lcd_command(0x06); // cursorul avanseaza automat
    lcd_command(0x0C); // display on, cursor off
}

void lcd_clear(void)
{
    // Stergem ecranul LCD.
    lcd_command(0x01);
    _delay_ms(2);
}

void lcd_set_cursor(uint8_t row, uint8_t col)
{
    // Adresele de inceput pentru randurile unui LCD 20x4.
    // Randurile sunt indexate de la 0 la 3.
    uint8_t offsets[] = {0x00, 0x40, 0x14, 0x54};

    if (row > 3)
    {
        row = 3;
    }

    if (col > 19)
    {
        col = 19;
    }

    lcd_command(0x80 | (offsets[row] + col));
}

void lcd_print(const char *text)
{
    // Afisam textul caracter cu caracter pana la terminatorul '\0'.
    while (*text)
    {
        lcd_data(*text);
        text++;
    }
}

void lcd_print_u32(uint32_t value)
{
    // Convertim un numar pe 32 de biti in text si il afisam.
    char buffer[11];
    ultoa(value, buffer, 10);
    lcd_print(buffer);
}

void lcd_print_u16(uint16_t value)
{
    // Convertim un numar pe 16 biti in text si il afisam.
    char buffer[6];
    utoa(value, buffer, 10);
    lcd_print(buffer);
}

// AFISAREA JOCULUI

uint16_t current_bet(void)
{
    // Returneaza miza curenta in functie de index.
    return bet_values[bet_index];
}

void grid_clear_to_dashes(void)
{
    // Umplem grila cu '-' pentru starea initiala.
    for (uint8_t r = 0; r < ROWS; r++)
    {
        for (uint8_t c = 0; c < COLS; c++)
        {
            grid[r][c] = '-';
        }

        // Terminator de sir pentru fiecare linie.
        grid[r][COLS] = '\0';
    }
}

void display_game(uint16_t multiplier)
{
    // Reafisam tot ecranul jocului.
    lcd_clear();

    lcd_set_cursor(0, 0);

    if (multiplier > 0)
    {
        // Daca exista castig, afisam multiplicatorul si creditele.
        lcd_print("WIN x");
        lcd_print_u16(multiplier);
        lcd_print(" Cr:");
        lcd_print_u32(credits);
    }
    else
    {
        // Daca nu exista castig, afisam creditele si miza curenta.
        lcd_print("Cr:");
        lcd_print_u32(credits);
        lcd_print(" Bet:");
        lcd_print_u16(current_bet());
    }

    // Afisam cele 3 randuri ale grilei.
    lcd_set_cursor(1, 0);
    lcd_print("1: ");
    lcd_print(grid[0]);

    lcd_set_cursor(2, 0);
    lcd_print("2: ");
    lcd_print(grid[1]);

    lcd_set_cursor(3, 0);
    lcd_print("3: ");
    lcd_print(grid[2]);
}

void display_not_enough_credits(void)
{
    // Mesaj afisat cand miza este mai mare decat creditele disponibile.
    lcd_clear();

    lcd_set_cursor(0, 0);
    lcd_print("Not enough credits");

    lcd_set_cursor(1, 0);
    lcd_print("Cr:");
    lcd_print_u32(credits);

    lcd_set_cursor(2, 0);
    lcd_print("Bet:");
    lcd_print_u16(current_bet());

    lcd_set_cursor(3, 0);
    lcd_print("Lower bet: BTN3");

    buzzer_error_sound();
    _delay_ms(900);

    display_game(0);
}

// GENERARE PSEUDO-ALEATOARE

static uint32_t get_system_ms_atomic(void)
{
    // system_ms are 32 de biti si este modificat in ISR.
    // Pentru a-l citi corect, oprim temporar intreruperile.
    uint8_t old_sreg = SREG;
    cli();

    uint32_t value = system_ms;

    SREG = old_sreg;

    return value;
}

void random_mix_seed(void)
{
    // Amestecam starea generatorului cu valori care se schimba in timp.
    // Timer1 nu mai este folosit pentru contrast, deci nu il mai folosim aici.
    rng_state ^= ((uint32_t)TCNT2 << 16);
    rng_state ^= ((uint32_t)TCNT0 << 8);
    rng_state ^= get_system_ms_atomic();
    rng_state ^= credits;
    rng_state ^= current_bet();
}

uint8_t random_0_to_5(void)
{
    // Generator pseudo-aleator simplu de tip LCG.
    // Rezultatul final este redus la intervalul 0..5.
    rng_state = rng_state * 1103515245UL + 12345UL;
    return (uint8_t)((rng_state >> 16) % 6);
}

char random_letter_A_to_F(void)
{
    // Transformam numarul 0..5 in litera A..F.
    return (char)('A' + random_0_to_5());
}

void generate_grid(void)
{
    // Generam o grila noua de 3 x 5 litere.
    random_mix_seed();

    for (uint8_t r = 0; r < ROWS; r++)
    {
        for (uint8_t c = 0; c < COLS; c++)
        {
            grid[r][c] = random_letter_A_to_F();
        }

        grid[r][COLS] = '\0';
    }
}

// LOGICA DE CASTIG

uint8_t line_multiplier(char line[])
{
    // Verificam un singur rand.
    // Conteaza doar literele identice care pornesc de la primul caracter.

    char first = line[0];
    uint8_t count = 1;

    for (uint8_t i = 1; i < COLS; i++)
    {
        if (line[i] == first)
        {
            count++;
        }
        else
        {
            break;
        }
    }

    if (count >= 5)
    {
        return 50;
    }

    if (count >= 4)
    {
        return 15;
    }

    if (count >= 3)
    {
        return 3;
    }

    return 0;
}

uint16_t total_multiplier(void)
{
    // Calculam suma multiplicatorilor de pe toate cele 3 randuri.
    uint16_t total = 0;

    for (uint8_t r = 0; r < ROWS; r++)
    {
        total += line_multiplier(grid[r]);
    }

    return total;
}

// ANIMATIE LED PENTRU CASTIG

uint8_t delay_check_buttons(uint16_t duration_ms)
{
    // Asteptam duration_ms milisecunde, dar verificam in timpul asteptarii daca utilizatorul apasa BTN1 sau BTN2.
    while (duration_ms > 0)
    {
        uint8_t action = check_win_stop_buttons();

        if (action != 0)
        {
            return action;
        }

        _delay_ms(1);
        duration_ms--;
    }

    return 0;
}

uint8_t fade_green_up(void)
{
    // Crestere treptata a luminozitatii LED-ului verde.
    red_set(0);

    for (uint16_t duty = 0; duty <= 255; duty++)
    {
        green_set((uint8_t)duty);

        uint8_t action = delay_check_buttons(2);
        if (action != 0)
        {
            return action;
        }
    }

    return 0;
}

uint8_t fade_green_down(void)
{
    // Scadere treptata a luminozitatii LED-ului verde.
    red_set(0);

    for (int16_t duty = 255; duty >= 0; duty--)
    {
        green_set((uint8_t)duty);

        uint8_t action = delay_check_buttons(2);
        if (action != 0)
        {
            return action;
        }
    }

    return 0;
}

uint8_t fade_red_up(void)
{
    // Crestere treptata a luminozitatii LED-ului rosu.
    green_set(0);

    for (uint16_t duty = 0; duty <= 255; duty++)
    {
        red_set((uint8_t)duty);

        uint8_t action = delay_check_buttons(2);
        if (action != 0)
        {
            return action;
        }
    }

    return 0;
}

uint8_t fade_red_down(void)
{
    // Scadere treptata a luminozitatii LED-ului rosu.
    green_set(0);

    for (int16_t duty = 255; duty >= 0; duty--)
    {
        red_set((uint8_t)duty);

        uint8_t action = delay_check_buttons(2);
        if (action != 0)
        {
            return action;
        }
    }

    return 0;
}

uint8_t win_animation_until_button(void)
{
    // Animatia de castig ruleaza pana cand utilizatorul apasa:
    // BTN1 -> spin din nou
    // BTN2 -> reset
    uint8_t action;

    while (1)
    {
        leds_off();
        action = delay_check_buttons(150);
        if (action != 0) return action;

        action = fade_green_up();
        if (action != 0) return action;

        action = delay_check_buttons(150);
        if (action != 0) return action;

        action = fade_green_down();
        if (action != 0) return action;

        leds_off();
        action = delay_check_buttons(150);
        if (action != 0) return action;

        action = fade_red_up();
        if (action != 0) return action;

        action = delay_check_buttons(150);
        if (action != 0) return action;

        action = fade_red_down();
        if (action != 0) return action;
    }
}

// ACTIUNI ALE JOCULUI

void reset_game(void)
{
    // Revenim la starea initiala a jocului.
    credits = START_CREDITS;
    bet_index = 2; // miza revine la 10 credite
    grid_clear_to_dashes();
    leds_off();
    buzzer_off();
}

void decrease_bet(void)
{
    // Scadem miza.
    // Lista de mize este circulara: daca suntem la prima valoare, trecem la ultima.
    if (bet_index == 0)
    {
        bet_index = BET_COUNT - 1;
    }
    else
    {
        bet_index--;
    }
}

void increase_bet(void)
{
    // Crestem miza.
    // Lista de mize este circulara: dupa ultima valoare revenim la prima.
    bet_index++;

    if (bet_index >= BET_COUNT)
    {
        bet_index = 0;
    }
}

uint8_t spin_once(void)
{
    // Executa o singura runda de joc.

    // Returneaza:
    // 0 = spin terminat normal
    // 1 = in timpul animatiei s-a apasat BTN1, deci se cere spin din nou
    // 2 = in timpul animatiei s-a apasat BTN2, deci se cere reset
    uint16_t bet = current_bet();

    if (credits < bet)
    {
        display_not_enough_credits();
        return 0;
    }

    // Platim miza.
    credits -= bet;

    // Generam cele 3 randuri de litere.
    generate_grid();

    // Calculam multiplicatorul total si castigul.
    uint16_t multiplier = total_multiplier();
    uint32_t payout = (uint32_t)bet * (uint32_t)multiplier;

    if (multiplier > 0)
    {
        // Daca exista castig, adaugam plata la credite.
        credits += payout;
        display_game(multiplier);

        buzzer_win_sound();

        return win_animation_until_button();
    }

    // Daca nu exista castig, doar afisam noua grila.
    display_game(0);
    return 0;
}

// PROGRAM PRINCIPAL

int main(void)
{
    // Initializam toate componentele hardware.
    // Nu mai exista initializare pentru pinul de contrast, deoarece contrastul nu mai este controlat din cod.
    led_pwm_init();
    debounce_timer_init();
    buttons_init();
    buzzer_init();

    i2c_init();
    lcd_init();

    // Setam starea initiala a jocului si o afisam.
    reset_game();
    display_game(0);

    // Activam intreruperile globale dupa ce toate modulele sunt configurate.
    sei();

    while (1)
    {
        // BTN1 porneste o runda de joc.
        if (button_event(BTN1))
        {
            uint8_t action = 1;

            while (action == 1)
            {
                action = spin_once();
            }

            if (action == 2)
            {
                reset_game();
            }

            leds_off();
            display_game(0);
        }

        // BTN2 reseteaza jocul.
        if (button_event(BTN2))
        {
            reset_game();
            display_game(0);
        }

        // BTN3 scade miza.
        if (button_event(BTN3))
        {
            decrease_bet();
            display_game(0);
        }

        // BTN4 creste miza.
        if (button_event(BTN4))
        {
            increase_bet();
            display_game(0);
        }
    }
}
