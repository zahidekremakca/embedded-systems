# Hyperbee — T3 Gemstone Gömülü Yazılım

Hyperbee Hyperloop takımı için **T3 Gemstone O1** (TI AM67A) kartı üzerinde endüstriyel sensör haberleşmesi (SPI, I2C, RS485) ve veri toplama yazılımı omurgası.

## Klasör Yapısı

```text
T3gemstone/
├── .vscode/          # Önerilen VS Code eklentileri ve editör ayarları
├── config/           # Bus ve sensör yapılandırma dosyaları (port, baudrate, adres vb.)
├── docs/             # Pinout, datasheet, bağlantı şemaları ve protokol notları
├── scripts/          # Kart üzerinde bus tarama ve kurulum yardımcı betikleri
├── src/
│   ├── bus/          # SPI, I2C ve RS485/UART haberleşme katmanı
│   ├── sensors/      # Endüstriyel sensör sürücüleri (Shark vb.)
│   └── app/          # Ana veri toplama / kontrol döngüsü
├── tests/            # Birim testler ve donanım doğrulama testleri
└── requirements.txt  # Hedef kart (Linux) için Python bağımlılıkları
```

## Önerilen VS Code Eklentileri

`.vscode/extensions.json` içinde tanımlı eklentiler:
- **Python & Pylance** (`ms-python.python`, `ms-python.vscode-pylance`)
- **C/C++ & CMake Tools** (`ms-vscode.cpptools`, `ms-vscode.cmake-tools`)
- **Remote - SSH** (`ms-vscode-remote.remote-ssh`) — T3 Gemstone kartına uzaktan bağlanıp doğrudan kart üzerinde geliştirme yapmak için
- **Serial Monitor** (`ms-vscode.vscode-serial-monitor`) — UART / RS485 hatlarını izlemek için
- **YAML & EditorConfig** (`redhat.vscode-yaml`, `editorconfig.editorconfig`)

## Hedef Kart Kurulumu (T3 Gemstone - Linux)

Kart üzerindeki Python ortamında gerekli paketleri kurmak için:

```bash
pip install -r requirements.txt
```
