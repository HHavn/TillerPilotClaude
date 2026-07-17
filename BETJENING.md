# TillerPilotClaude — Betjeningsvejledning

---

## Knapper

| Knap | Placering |
|------|-----------|
| `-` | KBD1, venstre |
| `+` | KBD2, højre |

---

## Start

1. Tænd strøm
2. LED blinker langsomt (1 Hz) — søger GPS fix
3. LED blinker hurtigt (5 Hz) — GPS fix, klar til brug

**Gyro-kalibrering ved boot** (første gang, eller efter flytning):
- Hold begge knapper nede ved opstart
- LED blinker hurtigt i 10 sek — hold båden stille
- Slæk knapper — klar

> Enheden husker kalibreringen. Under sejlads justeres gyro-offset automatisk vha. GPS, så kalibreringen bliver bedre og bedre for hvert sejl.

---

## STANDBY — manuel styring

LED blinker hurtigt (5 Hz).

| Knap | Handling |
|------|----------|
| `+` holdt | Drejer styrbord |
| `-` holdt | Drejer bagbord |
| Slip | Motor stopper |

---

## Aktivér autopilot

Hold begge knapper i **300 ms** → LED lyser konstant → **AKTIV**

Autopiloten husker den aktuelle kurs som målkurs.

GPS-trim starter automatisk når GPS har fix og fart > 0.5 kn. Gyro-offset justeres automatisk hvert 30. sek baseret på GPS-data.

---

## AKTIV — kursholding

LED lyser konstant (GPS OK) eller konstant + ét blink hvert 5. sek (ingen GPS).

| Knap | Handling |
|------|----------|
| `+` enkelt tryk | Ny kurs 2° mod styrbord |
| `-` enkelt tryk | Ny kurs 2° mod bagbord |
| Begge 300 ms | Tilbage til STANDBY |

Tryk flere gange for større kursændring (10 tryk = 20°).

---

## Deaktivér autopilot

Hold begge knapper i **300 ms** → LED blinker igen → **STANDBY**

---

## PD-menu — juster følsomhed

Kun muligt i STANDBY. Hold begge knapper i **3 sek**.

LED blinker (1–6 blink = aktuel parameter):

| Blink | Parameter | Funktion |
|-------|-----------|----------|
| 1 blink | KP_LO | Styrekraft ved lav fart (< 1.5 kn) |
| 2 blink | KP_HI | Styrekraft ved høj fart (> 5 kn) |
| 3 blink | KD_LO | Dæmpning ved lav fart |
| 4 blink | KD_HI | Dæmpning ved høj fart |
| 5 blink | KR_LO | Ror-feedback ved lav fart |
| 6 blink | KR_HI | Ror-feedback ved høj fart |

| Knap | Handling |
|------|----------|
| `+` | Øg værdi |
| `-` | Sænk værdi |
| Begge kort | Næste parameter |
| Begge 3 sek | Gem og afslut |

**Tommelfingerregler:**
- Båden svinger frem og tilbage → sænk KP eller øg KD
- Båden reagerer for langsomt → øg KP
- Motor kører for langt ud → øg KR

---

## Factory Reset

Kun muligt i STANDBY. Hold begge knapper i **8 sek**.

LED blinker hurtigt i 3 sek → genstarter med fabriksindstillinger.

Nulstiller: gains, adaptiv trim og gyro-kalibrering (inkl. automatisk justeret offset).

---

## LED oversigt

| Mønster | Betydning |
|---------|-----------|
| Langsom blink 1 Hz | STANDBY — søger GPS |
| Hurtig blink 5 Hz | STANDBY — GPS fix |
| Konstant | AKTIV — GPS OK |
| Konstant + blink/5 sek | AKTIV — GPS mangler |
| Blink 1–6 gange, pause | PD-menu aktiv |
| 15 hurtige blink | Factory reset |

---

## Vejledning ved problemer

**Autopilot reagerer ikke på kursændringer**
→ Tjek at LED lyser konstant (AKTIV med GPS)
→ Vent på stabilt GPS-fix (kan tage op til 1 min)

**Båden svinger frem og tilbage**
→ Adaptiv PD reducerer automatisk følsomheden
→ Kan justeres manuelt via PD-menu (sænk KP, øg KD)

**Motor kører hele vejen ud**
→ Øg KR via PD-menu

**Autopilot holder forkert kurs / gyro driver**
→ GPS-trim korrigerer automatisk hvert 5. sek (kræver fart > 0.5 kn og GPS-fix)
→ Gyro-offset justeres automatisk hvert 30. sek under sejlads
→ Deaktivér, ret kursen manuelt i STANDBY, aktivér igen hvis drift er stor
→ Efter 10 min. sejlads med GPS-fix er gyro-offset fuldt indlært og gemt til næste gang
