# DemoMotion: cijeli stack u jednom kontejneru

Za računala s Piperom, Orbbec Gemini kamerom i NVIDIA GPU-om (RTX 50xx radi, torch je cu128).
U kontejneru rade GUI (:8080), debug konzola (:8091), dash bridge (:9094) i WebRTC (:8181, :8182).
GUI sam pokreće driver, MoveIt, arm_api2, kameru, SAM2, WiLoR i MegaPose.

```bash
./demomotion.sh build      # povuče vrhove grana iz repos.yaml i builda image
./demomotion.sh up         # http://localhost:8080 (builda sam ako imagea još nema)
./demomotion.sh attach     # tmux s logovima servisa (Ctrl-b d za izlaz)
./demomotion.sh down
```

Nema pripreme računala: `demomotion.sh` sam provjeri Docker, SSH ključ i NVIDIA runtime, napravi
mape za podatke (`~/demomotion_data`) i javi što fali. `.env` je opcionalan (`.env.example`).

## Preduvjeti

- Ubuntu, Docker s compose v2 i buildx, NVIDIA driver i NVIDIA Container Toolkit
- SSH ključ s pristupom `CroboticSolutions` repoima, učitan u agent (`ssh-add -l`)
- Piper USB-CAN adapter spojen (`can0`); GUI ga sam digne na 1 Mbit/s
- Internet: build skida i modele (~3.8 GB, ispod)
- Prvi build traje dugo (torch, pytorch3d za FoundationPose: 20-40 min po arhitekturi, depthai,
  Orbbec) i image je velik (~29 GB). Kasniji buildovi ponovno grade samo kod, i to samo ako se
  neka grana pomakla. pytorch3d i nvdiffrast ostaju u cacheu.

## Modeli

Modeli su **u imageu** (`/models`, ~3.8 GB). Build ih skine iz javnih izvora u zasebnom stageu
(`scripts/download_models.py`) i provjeri SHA256 prema verzijama iz razvojnog kontejnera.
Skidaju se jednom i ostaju u build cacheu (do `docker builder prune`):

```
/models/
├── sam/sam2.1_hiera_large.pt          857 MB   dl.fbaipublicfiles.com (Meta)
├── wilor/wilor_final.ckpt             2.4 GB   huggingface.co/spaces/rolpotamias/WiLoR
├── wilor/detector.pt                   52 MB   isto
├── megapose/                          248 MB   paris.inria.fr arhiva (MegaPose)
└── foundationpose/                    247 MB   NVIDIA Google Drive (FoundationPose README)
```

**MANO** (`MANO_RIGHT.pkl`, `MANO_LEFT.pkl`) je u našem WiLoR forku (`mano_data/mano/`) i
dolazi s kodom.

**Licence:** MANO i WiLoR težine se ne smiju redistribuirati. Zato `CroboticSolutions/WiLoR`
mora ostati privatan, a image se **ne smije pushati u javni registry** (npr. javni Docker Hub).

## Kalibracija

Kalibracije (hand-eye, TCP, dubina) su u privatnom repou
[`CroboticSolutions/demomotion_calibration`](https://github.com/CroboticSolutions/demomotion_calibration),
mapa po fizičkom postavu (robot + kamera + alat). **Postav je ime računala** (npr. `toni-legion`),
pa ne treba ništa podešavati. `DEMOMOTION_CALIBRATION_SET` u `.env` treba samo ako ime računala
nije jedinstveno (`ubuntu`, `localhost` se ne koriste) ili jedno računalo vozi više postava.

Kontejner pri pokretanju sam klonira repo u Docker volume `calibration` (`/root/calibration`),
a kasnije napravi `pull` ako nema nespremljenih kalibracija. Za to koristi tvoj SSH agent s hosta
(`./demomotion.sh up` ga proslijedi). `ARMS_CALIBRATION_DIR` pokazuje na `/root/calibration/<postav>`,
pa nova kalibracija iz GUI-ja (Apply) završi ravno u checkoutu. U git ide s:

```bash
./demomotion.sh save-calibration "hand-eye nakon zamjene nosača"
```

Volume preživi rebuild i `down`; briše ga samo `docker compose down -v`, zato prije toga spremi.

**Nikad ne uzimaj tuđi postav**: kalibracija vrijedi samo za hardver na kojem je napravljena, a s
krivom robot ide na krive pozicije bez ikakve greške. Novo računalo dobije praznu mapu sa svojim
imenom: do prve kalibracije kroz GUI xacro koristi nominalne (CAD) vrijednosti, a
`save-calibration` tu mapu sprema u repo.

## Podaci

`DEMOMOTION_DATA` u `.env`. Sve što mora preživjeti novi image je tu (kalibracije su u Docker volumeu, gore):

| Mapa | U kontejneru | Što |
|---|---|---|
| `ros_home/` | `/root/.ros` | ROS logovi |
| `bags/` | `/root/bags` | snimljeni bagovi |
| `diagnostics/` | `/root/arms_ws/diagnostics` | dijagnostika iz GUI-ja |
| `logs/` | `/var/log/arm_api2_gui` | launch logovi GUI-ja |
| `plan_capsules/`, `weld_runs/` | `/root/arm_perception/...` | planovi i zapisi izvedenih šavova |
| `plan_exams/`, `plan_tuning/`, `registration_exams/` | `/root/arm_perception/...` | replay, exam i tuning rezultati |
| `settings/` | `/root/arm_perception/settings` | `welding_presets.json` |
| `digital_twin/` | `/root/digital_twin` | snimke digital twina |
| `block_groups/`, `gui_config/`, `cache/`, `megapose_cache/` | | ostalo |

## Koja verzija koda

`repos.yaml` prati **grane**. Svaki `./demomotion.sh build` uzme njihov vrh, a točni commitovi
koji su ušli u image su u `/root/arms_ws/VERSIONS.yaml` (`./demomotion.sh versions`).
Upstream SAM2 je fiksiran na commit (`SAM2_COMMIT` u Dockerfileu).

Python paketi su zaključani u `requirements/` (izvučeni iz razvojnog kontejnera skriptom
`scripts/freeze_py_global.py`). Novi paket: dodati ga u razvojni kontejner, regenerirati lock
i commitati.

## NEURA LARA 8

`neura_driver` (ros2_control plugin za pravi LARA 8) treba NEURA C++ SDK. Build ga skine s fiksnog
commita javnog repoa (`neura_lara8/scripts/fetch_neura_sdk.sh`, sha256) u `/opt/neura_sdk`; bez njega
build pada. Za pravi robot u `.env` postavi `LARA8_SERIAL_NUMBER` (NEURA GUI, Info). Računalo mora
biti u `192.168.2.x` (kontroler je `192.168.2.13`), a na privjesku uključen external mode.
Kontejner je na mreži hosta, pa vrijedi mrežna postavka hosta.

## Ograničenja prve verzije

- FoundationPose CUDA ekstenzije se kompajliraju za `FP_CUDA_ARCHS` iz `.env` (zadano RTX 30xx/40xx/50xx).
  GPU izvan tog popisa javi "no kernel image is available": dodaj njegovu arhitekturu i ponovno buildaj.
- Bez kalibracije (`DEMOMOTION_CALIBRATION_SET`) stack **ne javlja grešku**: xacro tiho uzme nominalne
  (CAD) vrijednosti iz `piper_description/config/calibration/*_default.yaml`, koje su od stvarnih
  daleko nekoliko milimetara. Na novom računalu prvo kalibriraj (hand-eye, TCP).
- `privileged: true` i finalni image = build stage. Sužavanje ovlasti i smanjivanje imagea dolaze kasnije.
- Kontejner koristi CycloneDDS samo na loopbacku: ROS topici nisu vidljivi s drugih računala
  (GUI u browseru jest).
