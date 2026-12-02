# Eksisterende forskning på autonom oppdragsløsning

Den foreslåtte arbeidsdelingen har klare paralleller til etablerte robotarkitekturer. Oppdragsstyringen velger hva roboten skal gjøre, navigasjonen beregner hvordan den kommer dit, og reguleringen følger bevegelsesreferansen. Det som må utformes for vår AUV, er hvordan oppgavesoner, sonar- og vision-observasjoner, usikker egenpose og lokal innretting kobles sammen i bassenget. Se [kandidatløsningen](README.md) for prosjektets design.

## Oppdragsstyring og modulær autonomi

### Bonasso og Kortenkamp (1995) — 3T

**Funn.** 3T deler styringen i planlegging, oppgavesekvensering og reaktive ferdigheter. Sekvenseringen kan bytte handling når en hendelse inntreffer, ved tidsavbrudd eller når planen endres. Forfatterne beskriver erfaringer fra flere robotprosjekter. [Artikkel, særlig figur 1](https://cdn.aaai.org/Symposia/Spring/1995/SS-95-02/SS95-02-005.pdf)

**Fordel.** Oppdragslogikken kan aktivere søk, innretting eller avbrudd via samme grensesnitt uten å kjenne detaljene i thrusterreguleringen. **Begrensning.** Arkitekturen gir ingen ferdige regler for når en sonardeteksjon bør bekreftes eller når roboten bør avbryte. Det er regler vi må definere og teste.

### Macenski mfl. (2020) — ROS 2 Navigation2

**Funn.** Nav2 bruker et atferdstre til å koordinere planlegging, kontroll og håndtering av situasjoner der navigasjonen står fast. Artikkelen beskriver et forsøk på en universitetscampus. [Artikkel](https://arxiv.org/pdf/2003.00368v2)

**Fordel.** Et praktisk eksempel på modulær navigasjon. Vi kan bytte mellom waypoint, vektorfelt og lokal innretting mens de bruker samme reguleringsgrensesnitt. **Begrensning.** Systemet i artikkelen er utviklet for bakkeroboter. Sensorer, dybdestyring og AUV-dynamikk må håndteres i vår løsning. For ett bassengoppdrag kan en tilstandsmaskin gi de samme klare overgangene med færre komponenter.

## Målsøk, kart og innretting

### Zheng, Paul og Tellex (2023) — GenMOS

**Funn.** GenMOS vedlikeholder en sannsynlighetsfordeling for mål, bruker et eget kart for hindringer og velger neste observasjonssted basert på hva roboten forventer å kunne se der. Forsøkene omfatter simulering, to fysiske robotplattformer og en demonstrasjon med globalt 2D-søk og lokalt 3D-søk. I ett simulert oppsett over 20 forsøk oppnådde planleggeren 100 % suksess mot 85 % for den enklere metoden som prioriterte høyest antatt målposisjon. Det er et resultat fra det oppsettet. [Artikkel, figur 3, §IV-C og tabell I](https://arxiv.org/pdf/2303.03178v2)

**Fordel.** Forklarer hvorfor det kan være nyttig å kjøre til et sted der kameraet eller sonaren kan sjekke flere sannsynlige områder. Et søk uten funn gir mer informasjon når det aktuelle området faktisk var synlig. **Begrensning.** Systemet bruker en 3D-representasjon, estimerte kameraposer, punkt­skyer og POMDP-planlegging. Forfatterne beskriver også feil på grunn av manglende deteksjoner. Første bassengversjon kan bruke et 2D-målkart og rangere noen få observasjonssteder etter deteksjonsmulighet og reisekostnad.

Vedlegg: [GenMOS PDF](referanser/Zheng_Paul_Tellex_2023_GenMOS.pdf), uendret arXiv-versjon 2 av Kaiyu Zheng, Anirudha Paul og Stefanie Tellex, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). [Kilde og lisens](https://arxiv.org/html/2303.03178v2)

### Elfes (1989) — Occupancy grids

**Funn.** Et rutenett kan oppdateres trinnvis fra avstandsmålinger, med en målemodell som beskriver hva sensoren kan observere. Figur 15 viser hvordan usikkerhet i robotens posisjon kan påvirke kartet. [Artikkel](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated4/elfes_occup_grids.pdf)

**Fordel.** Et eget hindringskart gjør det mulig å ta hensyn til sonarobservasjoner og usikkerhet når vi planlegger farbar vei. Flere celler kan være opptatt samtidig, mens cellene i en fordeling for ett måls posisjon representerer konkurrerende plasseringer. **Begrensning.** Feil sensorvinkel, feil pose eller gjentatte korrelerte målinger kan gi et misvisende kart. Målemodell og kalibrering må testes på riggen.

### Lindemann og LaValle (2009) — Bevegelse med vektorfelt

**Funn.** Forfatterne deler det farbare rommet inn i celler og glatter lokale felt til et globalt felt. Det gir en bevegelsesretning fra robotens nåværende tilstand. De viser matematisk konvergens og kollisjonsfrihet for modellen og kartforutsetningene i artikkelen. [Artikkel, særlig §II](https://lavalle.pl/papers/LinLav09.pdf)

**Fordel.** Gir faglig grunnlag for å slå opp ønsket retning der AUV-en er akkurat nå. **Begrensning.** Garantiene krever riktig hindringsgeometri og at roboten kan følge feltet. Med usikkert kart, treghet og begrenset pådrag trenger vi lokal hindringskontroll og test av sporingsfeil.

### LaValle (2006) — Bølgefront på rutenett

**Funn.** Bølgefront beregner gjenværende reisekostnad ved å spre seg bakover fra målområdet. Ved lik steglengde og -kostnad brukes bølgefront. Ved ulike positive kostnader kan en baklengs Dijkstra-beregning gi et felt som tar hensyn til dem. Dette er et lærebokavsnitt om metoden. [*Planning Algorithms*, §8.2.3](https://msl.cs.illinois.edu/~lavalle/planning/node372.html) · [Bok-PDF, kapittel 8](https://msl.cs.uiuc.edu/~lavalle/planning/book.pdf#page=197)

**Fordel.** Den enkleste oppskriften her for å lage pilene i kandidatens grid og lede roboten rundt kjente hindringer. **Begrensning.** Retninger kan hoppe ved cellegrenser, og resultatet avhenger av kostnadene og hindringskartet. For vektede steg bør retningen velges etter summen av stegets kostnad og naboens gjenværende reisekostnad.

### Chaumette og Hutchinson (2006) — Visuell servostyring

**Funn.** Artikkelen beskriver to hovedmåter å bruke ferske kameraobservasjoner i en reguleringssløyfe: styre fra bildefeil eller styre fra en estimert relativ pose. [Artikkel](https://web.mit.edu/amcp/OldFiles/drg/Chaumette_Part_I.pdf)

**Fordel.** Støtter overgangen fra grovt søk til lokal innretting. Bildet kan gi venstre/høyre-korreksjon, mens stereo eller en tilordnet sonarobservasjon kan bidra med avstand. **Begrensning.** Tap av mål, feil deteksjon og feil dybde eller kameramodell kan gi dårlig styring. Gjør overgang til innretting betinget av ferske, konsistente observasjoner og test hva som skjer ved bortfall.

## Hva dette betyr for kandidaten

1. Definer oppgaven som en sone med usikker plassering. Hold målsannsynlighet og hindringsinformasjon i egne kartlag.
2. Velg et sted som kan avklare hvor målet er. Test om det gir raskere eller sikrere funn enn et fast sveip under samme forhold.
3. Beregn kurs med bølgefront eller Dijkstra når observasjonsstedet er valgt. Bruk samme bevegelsesgrensesnitt i waypoint-testen og felt-testen, slik at forskjeller i regulering ikke forveksles med forskjeller i planleggingen.
4. Bytt til lokal innretting etter bekreftet mål. Logg hvorfor roboten byttet modus, hvilke observasjoner den brukte og hvordan bevegelsen fulgte referansen.

Fellesnevneren i litteraturen er tydelig ansvar mellom modulene. Det gjør at søk kan prøves med syntetiske observasjoner og regulatoren testes med faste referanser. For feltvalget kan dere sammenligne gjennomføringstid, fullføringsrate og antall nye søk på de samme bassengscenarioene.
