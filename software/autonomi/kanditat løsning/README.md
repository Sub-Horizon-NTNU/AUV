# Kandidatløsning for autonomi i basseng

Status 2. desember 2026: konsept og forslag til tester. Ingen autonomikontroller er implementert eller validert gjennom dette notatet. Illustrasjonene er syntetiske eksempler, ikke oppmålt bane eller beregnet sensorperformance.

## Mål og forutsetninger

AUV-en skal finne og utføre oppgaver uten å være avhengig av nøyaktig forhåndskjente objektkoordinater. Et grovt bassengkart angir forventede oppgavesoner. Under oppdraget oppdaterer sonar og vision målangivelsen. Et retningsfelt leder roboten mot egnet søkeområde eller innkjøringspunkt. Lokal innretting bygger på ferske relative observasjoner.

Cockpit er ønsket operatørflate for mission planning og visning av sensorfusjonens posisjon. Den konkrete integrasjonen og koordinatrepresentasjonen er ikke avklart. Oppdragslogikk og bevegelsesbeslutninger skal kunne kjøres på roboten.

Vision-hardware er ikke tilgjengelig for full testing ennå. Planlagt regneenhet er Jetson Orin Nano. Dome er foreløpig hovedvalg for kamera; flat port vurderes der konstruksjon og plassering tilsier det. Kalibrering og stereomodell må velges per faktisk optisk oppsett. Light ESS og LightStereo-S er kandidater til tett stereodybde. Sparsom stereo-/visuell-inertiell SLAM kan være et separat spor; tett dybde kreves ikke av alle SLAM-systemer.

## Systemets arbeidsdeling

![Arkitektur](visuals/03_arkitektur.png)

| Del | Ansvar | Leverer |
| --- | --- | --- |
| Sensorbehandling | Tidsstempling, sensorstatus, transformasjoner og målekvalitet | Observasjoner i definerte koordinatsystemer |
| Egenposisjonsfusjon | Kombinere IMU, DVL, trykk og aktuelle sonarobservasjoner | Posisjon, orientering, hastighet og usikkerhet |
| Målfusjon | Kombinere soner og sonar-/vision-observasjoner av objekter | Målhypoteser, identitet og usikkerhet |
| Oppdragsstyring | Velge oppgave, søk, bekreftelse og gjenfinning | Aktiv modus og hensikt |
| Navigasjon | Velge søke-/ankomstområde og beregne felt | Ønsket bevegelse |
| Regulering | Følge bevegelsesreferanser og fordele pådrag | Thrusterkommandoer |

Sonar kan bidra både til egenposisjon og målplassering. Rollen avhenger av sonartype og tilgjengelig geometri. Én avstand til en vegg gir ikke alene en full posisjon. Vision skal i denne kandidaten ikke være primær kilde for AUV-ens egenposisjon; den forbedrer målangivelsen og lokal innretting. Dersom visuell odometri senere brukes i egenposisjonsfusjonen, er det en eksplisitt utvidelse.

## Kartlag og sannsynlighet

![Sannsynlighetskart](visuals/01_sannsynlighet.png)

Eksemplet viser hvordan en grov fordeling kan innsnevres, men også hvorfor to uforenlige observasjoner ikke bør gjennomsnittberegnes blindt. Kartet gjelder ett oppgavemål som antas å finnes i området. Dette er ikke det samme som et occupancy grid: flere ruter kan samtidig være opptatt av hindringer.

| Kartlag | Innhold | Oppdatering |
| --- | --- | --- |
| Basseng og grenser | Grov geometri og områder roboten kan operere i | Oppmåling og bekreftede korreksjoner |
| Oppgaveprior | Forventet plassering før deteksjon | Mission planning, med uttrykt usikkerhet |
| Observasjonslager | Originale retninger/avstander med kilde og tid | Hver gyldige observasjon |
| Målhypoteser | En eller flere mulige plasseringer per objekt | Datatilordning og målfusjon |
| Lokale hindringer | Nylig observert geometri nær roboten | Ferske sensorobservasjoner |
| Søkehistorikk | Hvor vi har sett og under hvilke siktforhold | Utført søk |
| Reisekostnad og felt | Avledet bevegelsesplan | Ved endret mål, geometri eller modus |

### Hvordan sannsynlighet kan beregnes

Skill mellom sannsynligheten for riktig objektidentitet og usikkerheten i plasseringen gitt at identiteten er riktig. En detektors confidence er ikke uten videre en kalibrert sannsynlighet.

For en diskret målcelle kan en Bayes-oppdatering uttrykkes som `ny sannsynlighet ∝ målingens likelihood i cellen × tidligere sannsynlighet`, etterfulgt av normalisering. Likelihood er en målemodell: hvor sannsynlig observasjonen ville vært dersom målet lå i cellen. Tallene må kalibreres med forsøk, ikke velges fordi et kart ser pent ut.

1. Start med en bred prior i oppgavesonen og en liten mulighet for plassering utenfor sonen dersom sonen ikke er en sikker grense.
2. En retningsobservasjon gir et vifteformet mulig område. Retning pluss avstand gir et mer avgrenset område.
3. Ta med usikkerhet i sensor, tidskobling, robotposisjon og orientering ved omregning til kartet.
4. Oppdater bare samme hypotese når objektidentitet og observasjoner er forenlige innen forventet feil.
5. Ved troverdig konflikt: behold flere hypoteser eller forkast/utsett en observasjon etter eksplisitte regler. Ikke plasser målet automatisk mellom to topper.
6. Manglende deteksjon reduserer sannsynlighet bare der målet burde vært synlig. Bruk synsfelt, okklusjon, sikt og forventet deteksjonsevne.

Nærhet alene er ikke nok til å ta gjennomsnitt. For uavhengige, tilnærmet normalfordelte målinger av samme størrelse kan presisjonsvektet fusjon være egnet. Felles feil i robotpose og kalibrering gjør observasjonene korrelerte. Mange like bilder er derfor ikke mange uavhengige bevis. Bruk konservativ vekting og begrens overkonfidens; vurder en estimator som håndterer korrelasjon før mer avansert fusjon innføres.

## Drift, kalibrering og interne koordinater

En felles forskyvning av robot og nylig observert mål kan bevare relativ geometri. Kontinuerlig målpeiling gjør lokal innretting mindre avhengig av absolutt kartposisjon. Dette skyldes tilbakekoblingen fra målobservasjoner; vektorfelt alene fjerner ikke drift. Sonar er planlagt som hjelp til å korrigere generell posisjonsdrift.

Hold et kontinuerlig lokalt bevegelsessystem, for eksempel `odom`, adskilt fra bassengkartets `map`. Globale korreksjoner kan oppdatere forholdet mellom disse uten å gi brå sprang i regulatorens referanser. `base_link` beskriver roboten; kamera, DVL, sonar og IMU får egne kjente transformasjoner. Valg av ENU/NED, akser, yaw-fortegn og enheter må dokumenteres konsekvent, også i Cockpit-koblingen.

Et gammelt mål følger ikke automatisk videre drift. Lagre rå observasjon og robotpose ved observasjonstidspunktet slik at målplassering kan revurderes etter korreksjoner. En korreksjon av nåværende pose er ikke nødvendigvis samme korreksjon for hele historikken. Dersom posehistorikken ikke kan korrigeres pålitelig, nedvekt eller bygg opp målestimatet på nytt fra ferske observasjoner.

Feil i sensorvinkel, avstandsskala eller tidssynkronisering er systematiske feil som ikke forsvinner ved gjennomsnittberegning. De kan lage et konsistent, men feil kart. Usikkerhet og kontrollmålinger må derfor også omfatte selve kartet og kalibreringen.

## Vektorfelt uten hardkodede mellomliggende waypoints

![Kostnad og vektorfelt](visuals/02_vektorfelt.png)

Illustrasjonen viser en reisekostnad og et felt beregnet rundt en syntetisk hindring med sikkerhetsmargin. Hver pil er en ønsket retning, ikke et sensoranslag. Kostnaden avtar mot ankomstområdet. Høy/lav verdi i et skalarfelt og positiv/negativ komponent i en vektor er forskjellige ting: en vektor har komponenter `(vx, vy)`, ikke én samlet positiv verdi.

Foreslått beregning:

1. Velg sannsynlig målområde eller et observasjonspunkt som kan avklare hypotesene. Ikke bruk gjennomsnittet mellom separate topper.
2. Definer egnet ankomstområde. Ikke kjør automatisk inn i objektets sentrum.
3. Legg inn hindringer, kroppsstørrelse og margin for posisjonsusikkerhet. Behandle ukjent område etter valgt oppdragspolicy.
4. Beregn laveste reisekostnad på griden, eksempelvis med Dijkstra fra ankomstområdet. Hindringer er ikke farbare.
5. La pilen i hver farbar celle peke mot en farbar nabo med lavere kostnad. Forby diagonal passasje gjennom blokkerte hjørner.
6. Sett hastighet separat fra retningen: reduser den ved mål, hindringer, dårlig sikt eller høy usikkerhet. Ingen rute betyr stopp eller omplanlegging.
7. Beregn feltet på nytt ved relevante endringer. Begrens endringer i kommando og unngå rask veksling mellom hypoteser.

Rent tiltrekkende/frastøtende potensialfelt kan gi lokale minima. Et reisekostnadsfelt er et bedre startpunkt for å lede rundt kartlagte hindringer, men er fortsatt avhengig av kartets kvalitet. Interpolering, glatting og robotens dynamikk kan gi avvik fra gridruten; en lokal kollisjonskontroll må godkjenne kommandoen.

## Oppdragslogikk og regulering

Foreslåtte tilstander: `FORBERED -> GÅ_TIL_SONE -> SØK -> BEKREFT -> STILL_INN -> UTFØR -> VERIFISER -> NESTE`. Tap av mål gir `GJENFINN`; svak lokalisering kan gi `RELOKALISER`. Tidsgrenser, antall forsøk og feilstatus bestemmer overgang til avbrudd. Grenser og avbrudd gjelder uansett navigasjonsmetode.

Et regelstyrt vurderingslag brukes først. Et lært valg av sensor/autonomimodus er utsatt: synkronisering og merking av video, logger og alternativer er ressurskrevende, og utfallet av et alternativ som aldri ble utført er ukjent. Logg beslutningsgrunnlaget fra starten uten å forutsette fremtidig AI-trening.

Waypoint og vektorfelt skal dele samme reguleringsgrensesnitt: ønsket hastighet i et definert koordinatsystem, ønsket dybde og enten heading eller yaw-rate med entydig modus. Ikke send feltpiler direkte til thrusterne.

Regulatoren må først testes med faste referanser: dybde/heading, hastighet, enkelt waypoint og stopp. Deretter testes felt med samme regulator. Begrens akselerasjon, fart, rotasjon og endringshastighet. Vurder anti-windup ved metning, filtrering og hysterese rundt mål/tilstandsoverganger. Logg referanse, målt/estimert respons og pådrag slik at planleggingsfeil skilles fra reguleringsfeil. Hvilke PID-sløyfer som kjøres i eksisterende autopilot versus autonomiprogrammet må avklares; unngå konkurrerende regulatorer.

## Problemer og mulige løsninger

| Problem | Konsekvens | Mulig tiltak og kontroll |
| --- | --- | --- |
| Sensorene måler forskjellige størrelser | Misvisende sammenligning og gjennomsnitt | Definer målemodell og koordinatsystem per kilde |
| Feil datatilordning | To objekter smeltes sammen | Identitetskrav, geometrisk gating og flere hypoteser |
| Felles feil i flere observasjoner | For høy tillit | Håndter korrelasjon og valider usikkerhet mot feil |
| Kalibrerings- eller tidsfeil | Forvrengt eller forskjøvet kart | Kontrollmål, tidsmåling og tester ved flere orienteringer |
| Sonar gir tvetydige ekko | Feil vegg/objektplassering | Kvalitetskrav, flere synsvinkler og konsistens over tid |
| Vision mister mål | Utdatert styring | Gyldighetstid, redusert fart og gjenfinningsmodus |
| Global pose korrigeres brått | Sprang i mål og kommando | Kontinuerlig lokal ramme og kontrollert omplanlegging |
| Feil hindringskart | Feltet leder inn i hindring | Fersk lokal kollisjonskontroll og sikkerhetsmargin |
| To sannsynlighetstopper | Gjennomsnitt uten fysisk støtte | Velg hypotese eller observasjon som skiller dem |
| Grid er for fin/grov | Unødig compute eller tap av passasjer | Velg oppløsning etter kroppsstørrelse, feil og detaljbehov |
| Feltreferansen hopper | Oscillasjon og dårlig PID-respons | Glatte referanser, hysterese og begrenset endringstakt |
| For stor GPU-belastning | Gamle bilder og forsinkede beslutninger | Mål hele pipelinen, bruk tidsstempler og dropp utdaterte data |

## Data som må følge observasjoner og beslutninger

Sensorobservasjon: måletid, mottakstid, kilde, koordinatsystem, måletype, verdi, usikkerhet, kvalitetsstatus og relevant kalibreringsversjon. Målhypotese: oppgave/identitet, observasjonsreferanser, fordeling/usikkerhet, sist oppdatert og bekreftelsesstatus. Egenpose: tidspunkt, transformasjon, usikkerhet og estimatorstatus. Beslutning: modus, aktiv hypotese, brukte observasjoner, utelatte observasjoner med årsak, kommando og utløst regel.

Sannsynlighetskart og navigasjonsfelt må aldri mates tilbake som uavhengige målinger og dermed telle samme informasjon flere ganger. Hvis samme sonarobservasjon brukes til både robotpose og målkart, må den delte usikkerheten tas med.

## Utviklingsrekkefølge og tester uten full hardware

1. Avklar sensorutvalg, autopilot, grensesnitt, akser og tidsgrunnlag. Definer dataformat og logger.
2. Lag simulator for ett mål i en usikker sone, kjent robotbevegelse og enkle observasjoner. Tilfeldig plassering brukes bare som simulert fasit.
3. Implementer flere målhypoteser og konservativ oppdatering. Test at tapte observasjoner og konflikter ikke gir falsk sikkerhet.
4. Beregn reisekostnad og felt med hindringer. Test blindveier, ingen rute, mål utenfor prior og flertoppede fordelinger.
5. Koble til samme regulatorgrensesnitt som waypoint-testing. Test metning, forsinkelse og glatte overganger.
6. Injiser bias, orienteringsfeil, drift, sonar-feilmatch, DVL-bortfall og posekorreksjoner. Kontroller at feil håndteres uten å late som simuleringen validerer virkelige sensorfeil.
7. Gjennomfør tanktester med uavhengige referansemål. Mål målposisjonsfeil, andel sann målplassering dekket av usikkerhetsområdet, tid til oppdagelse, fullføringsrate, minste hindringsavstand og regulatorrespons. Grenser settes ut fra krav før godkjenning.

Første demonstrasjon: gå mot sone, søk, bekreft ett mål, still inn og stopp på ønsket avstand. Waypoints beholdes som test og reserve.

## Åpne valg

- Sonartype, synsfelt og mulighet for objekt- eller veggobservasjoner.
- DVL, IMU, trykksensor, autopilot og deres tids-/kvalitetsgrensesnitt.
- Lokaliseringsmetode og hvordan posehistorikk korrigeres.
- Cockpit-integrasjon for lokalt bassengkart og autonomistatus.
- Bassengdimensjoner, oppgavetyper, hindringer og referanse for startpose.
- Krav til presisjon, hastighet, stopplengde, avbrudd og oppdateringsfrekvens.
- Gridoppløsning og om 2D med separat dybde er nok. Oppgaver i flere høyder kan kreve flere lag eller 3D.

## Tilhørende materiale

- [Eksisterende forskning](EKSISTERENDE_FORSKNING.md) oppsummerer relevante arbeider, fordeler, begrensninger og PDF-kilder.

- [Vision-dokumentasjon](../../../vision/README.md) i AUV-repositoriet.
- `lag_visualiseringer.py` regenererer PNG- og SVG-illustrasjonene med NumPy og Matplotlib.
- Illustrasjonene viser idé og datastrøm, ikke en ferdig simulator eller implementasjon av autonomien.
