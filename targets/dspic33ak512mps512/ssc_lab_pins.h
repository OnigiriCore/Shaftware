/* EV80L65A + EV74H48A mikroBUS B. DS70005563A Table 1.
 * DIM 33 CS RB12, 35 SCK RF9, 37 MISO RF8, 39 MOSI RF11.
 * RF8, RF9, RF11 are digital-only pads. */
#if !defined(__dsPIC33AK512MPS512__)
#error "EV80L65A needs dsPIC33AK512MPS512"
#endif
#define LAB_CS_RP 29u
#define LAB_MISO_RP 89u
#define LAB_SCK_RP 90u
#define LAB_CS _LATB12
static inline void lab_route(void)
{
    _TRISF8 = 1;
    _LATB12 = 1; _LATF9 = 0; _LATF11 = 0;
    _ANSELB12 = 0;
    _RP29R = 0; _RP89R = 0; _RP90R = 26; _RP92R = 25;
    _TRISB12 = 0; _TRISF9 = 0; _TRISF11 = 0;
}
static inline bool lab_routed(void)
{
    return _RP29R == 0 && _RP89R == 0 && _RP90R == 26 && _RP92R == 25 &&
           !_ANSELB12 && !_TRISB12 && !_TRISF9 && !_TRISF11 && _TRISF8;
}
