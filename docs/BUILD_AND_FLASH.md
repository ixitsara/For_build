# IvyMouse: วิธี Build และ Flash

ใช้กับ ZMK main (Zephyr 4.1) + PAW3395 + XIAO nRF52840 สองตัว (เมาส์ 1, ดองเกิล 1)
ลิงก์ไร้สายเป็น **Nordic ESB 2.4 GHz (ไม่ใช่ Bluetooth)** จากโมดูล
[badjeff/zmk-feature-split-esb](https://github.com/badjeff/zmk-feature-split-esb)

```
[PAW3395 + ปุ่ม + ล้อ] --SPI/GPIO--> XIAO "ivymouse_mouse"
                                        |  ESB 2.4 GHz, report ทุก 1 ms
                                        v
                                    XIAO "ivymouse_dongle" --USB 1000 Hz--> PC
```

## 1. โครงสร้าง repo

| ไฟล์ | หน้าที่ |
|---|---|
| `build.yaml` | รายการ firmware ที่ GitHub Actions จะ build |
| `config/west.yml` | เวอร์ชันของ ZMK / ไดรเวอร์ / ESB / nRF Connect SDK (pin ไว้ที่ commit ที่ทดสอบ build แล้ว) |
| `config/ivymouse.keymap` | ปุ่มอะไรทำอะไร (ใช้ร่วมทุกเวอร์ชัน) |
| `boards/shields/ivymouse/ivymouse_hw.dtsi` | **ขาทั้งหมด** ของเมาส์: ปุ่ม, เซนเซอร์, ล้อ, CPI, ความเร็ว SPI |
| `boards/shields/ivymouse/ivymouse_esb.dtsi` | address วิทยุ (เมาส์กับดองเกิลต้องตรงกัน) |
| `boards/shields/ivymouse/ivymouse_mouse.*` | เมาส์ไร้สาย |
| `boards/shields/ivymouse/ivymouse_dongle.*` | ดองเกิล USB |
| `boards/shields/ivymouse/ivymouse_usb.*` | เมาส์แบบมีสาย (เฟส 1) ไม่ต้องใช้ดองเกิล |
| `boards/shields/ivymouse/ivymouse_mouse_nonc.*` | เมาส์ไร้สาย คลิกซ้าย/ขวาต่อแบบ NO/NC (debounce แบบ SR latch) |
| `boards/shields/ivymouse/ivymouse_dongle_noled.*` | ดองเกิล USB แบบไม่มีไฟ LED แสดงแบต |
| `src/kscan_spdt.c`, `dts/bindings/ivymouse,kscan-spdt.yaml` | ไดรเวอร์อ่านสวิตช์ NO/NC แบบ SR latch |
| `src/paw3395_ll.c`, `Kconfig`, `CMakeLists.txt` | ไดรเวอร์ PAW3395 แบบ low-latency |

## 2. ต้องทำครั้งเดียวก่อน build

1. ลบไฟล์เก่าใน `config/` ที่ไม่ใช้แล้ว (ตอนนี้เหลือแต่คอมเมนต์ แต่ ZMK ยังโหลดอยู่):
   ```
   git rm config/xiao_ble.conf config/xiao_ble.overlay config/xiao_ble.keymap
   ```
2. ไฟล์ `.github/workflows/build.yml` ต้องใช้ `@main` (ZMK v0.3 build Zephyr 4.1 ไม่ได้):
   ```yaml
   jobs:
     build:
       uses: zmkfirmware/zmk/.github/workflows/build-user-config.yml@main
   ```

## 3. Build บน GitHub Actions

1. Commit แล้ว push ขึ้น GitHub:
   ```
   git add -A
   git commit -m "Wireless ESB mouse + dongle + scroll wheel"
   git push
   ```
2. เปิดแท็บ **Actions** บน GitHub แล้วกดเข้า run ล่าสุด
   (ถ้าไม่ได้ push ใหม่ กด **Run workflow** เพื่อสั่ง build เองได้)
3. รอจนทุก job ขึ้นเครื่องหมายถูกสีเขียว ครั้งแรกอาจนาน 10–20 นาที เพราะต้องดาวน์โหลด nRF Connect SDK และ nrfxlib
4. เลื่อนลงไปที่ **Artifacts** ดาวน์โหลด `firmware` แล้วแตกไฟล์ zip จะได้:

| ไฟล์ | Flash ลง |
|---|---|
| `ivymouse_mouse.uf2` | XIAO ในตัวเมาส์ |
| `ivymouse_dongle.uf2` | XIAO ที่ใช้เป็นดองเกิล |
| `ivymouse_mouse_nonc.uf2` | XIAO ในตัวเมาส์ ถ้าต่อคลิกซ้าย/ขวาแบบ NO/NC (ดูหัวข้อ 5.1) |
| `ivymouse_mouse_nonc_nobatt.uf2` | เหมือน `ivymouse_mouse_nonc` แต่ไม่วัดและไม่ส่งระดับแบตไปดองเกิล |
| `ivymouse_dongle_noled.uf2` | XIAO ที่ใช้เป็นดองเกิล ถ้าไม่ได้ต่อไฟ LED |
| `ivymouse_usb.uf2` | XIAO ในตัวเมาส์ ถ้าอยากใช้แบบมีสาย |
| `settings_reset.uf2` | ใช้ล้างค่าที่บันทึกไว้ในบอร์ด |

ถ้า build ล้มเหลว ให้เปิด job สีแดงแล้วดู log ที่ขั้น **West Build** บรรทัดที่มีคำว่า `error`
มักเกิดจากพิมพ์ชื่อ node, ขา หรือ Kconfig ผิด

## 4. Flash (ใช้ได้ทั้ง Windows และ macOS ไม่ต้องลงโปรแกรม)

ทำแบบเดียวกันกับ XIAO ทั้งสองตัว:

1. เสียบ XIAO เข้าคอมด้วยสาย USB-C ที่ส่งข้อมูลได้ (สายชาร์จอย่างเดียวใช้ไม่ได้)
2. **กดปุ่ม RESET สองครั้งติดกันเร็วๆ** ไฟเขียวจะกะพริบช้าๆ แล้วจะมีไดรฟ์ชื่อ `XIAO-SENSE` (หรือชื่อคล้ายกัน) โผล่ขึ้นมา
3. ลากไฟล์ `.uf2` ไปวางในไดรฟ์นั้น บอร์ดจะรีบูตเองและไดรฟ์จะหายไป
   (ถ้า Windows แจ้งว่า "ไดรฟ์ถูกถอดออกกะทันหัน" เป็นเรื่องปกติ)

ลำดับที่แนะนำเมื่อเปลี่ยนจาก firmware USB เดิมมาเป็นแบบไร้สาย:

1. Flash `settings_reset.uf2` ลง **ทั้งสองบอร์ด** (เพื่อล้างค่าที่บันทึกไว้จาก firmware เก่า)
2. Flash `ivymouse_dongle.uf2` ลงดองเกิล
3. Flash `ivymouse_mouse.uf2` ลงเมาส์
4. เสียบดองเกิลเข้า PC แล้วเปิดไฟเมาส์ (แบตเตอรี่ที่ขา BAT หรือเสียบ USB ก็ได้) ใช้งานได้ทันที ไม่ต้อง pair
   เพราะทั้งสองตัวใช้ address เดียวกันที่ fix ไว้ใน `ivymouse_esb.dtsi`

## 5. ต่อ scroll wheel

encoder ของล้อเมาส์แบบกลไกมี 3 ขา (A, C, B) ให้ต่อขากลาง (C หรือ common) ลง **GND**:

| ขา encoder | XIAO |
|---|---|
| A | D6 (P1.11) |
| B | D4 (P0.04) |
| C (กลาง) | GND |

ใช้ pull-up ภายใน ไม่ต้องใส่ตัวต้านทานเพิ่ม ส่วนคลิกกลางของล้อต่อที่ P1.05 เหมือนเดิม

ปรับใน `boards/shields/ivymouse/ivymouse_hw.dtsi` (node `wheel`):

- **หมุนแล้ว scroll กลับทิศ:** สลับสองบรรทัดใน `gpios` (หรือสลับสาย A กับ B)
- **หมุน 1 notch แล้วเลื่อน 2 บรรทัด:** ตั้ง `steps-per-period = <4>;`
- **ต้องหมุน 2 notch ถึงจะเลื่อน 1 ครั้ง:** ตั้ง `steps-per-period = <1>;`

## 5.1 คลิกซ้าย/ขวาแบบ NO/NC (`ivymouse_mouse_nonc`)

สวิตช์ 3 ขาอย่าง Huano มีขา COM, NO และ NC เวอร์ชันนี้ใช้ทั้ง NO และ NC
แล้วอ่านแบบ SR latch: ขา NO แตะ GND ครั้งแรก = กด, ขา NC แตะ GND ครั้งแรก = ปล่อย
หน้าสัมผัสเด้งได้เฉพาะกับขาที่มันเพิ่งแตะ ซึ่ง firmware เลิกฟังขานั้นไปแล้ว
จึง**ไม่มีเวลาหน่วง debounce ทั้งตอนกดและตอนปล่อย**

| ขา | GPIO | ต่อกับ |
|---|---|---|
| D0 | P0.02 | คลิกซ้าย ขา **NO** (ขาเดิม) |
| D1 | P0.03 | คลิกขวา ขา **NO** (ขาเดิม) |
| pad 015 (ใต้บอร์ด) | P0.15 | คลิกซ้าย ขา **NC** (เพิ่มใหม่) |
| pad 019 (ใต้บอร์ด) | P0.19 | คลิกขวา ขา **NC** (เพิ่มใหม่) |
| GND | | ขา COM ของทั้งสองสวิตช์ |

ขาอื่นเหมือน `ivymouse_mouse` ทุกขา ส่วน MB4, MB5 และคลิกกลางยังเป็นสวิตช์ 2 ขา debounce แบบเดิม
pad 015 / 019 มีเฉพาะบอร์ดที่มี pad เพิ่มด้านล่าง เช่น Super52840 (XIAO แท้ไม่มี)

firmware เปิด pull-up เฉพาะขาที่กำลังรอ ส่วนขาที่หน้าสัมผัสแตะอยู่ถูกตัดออก จึงไม่มีกระแสไหลผ่านสวิตช์ทั้งตอนกดและตอนปล่อย

**จับคู่เมาส์กับดองเกิล:** ใช้คู่ไหนก็ได้ ทุกตัวใช้ address วิทยุเดียวกัน

| | `ivymouse_dongle` (มี LED) | `ivymouse_dongle_noled` (ไม่มี LED) |
|---|---|---|
| `ivymouse_mouse` (NO อย่างเดียว) | ใช้ได้ | ใช้ได้ |
| `ivymouse_mouse_nonc` (NO/NC) | ใช้ได้ | ใช้ได้ |
| `ivymouse_mouse_nonc_nobatt` (NO/NC ไม่เช็กแบต) | ใช้ได้ แต่ไฟแบตไม่ขึ้น | ใช้ได้ |

**สำคัญ:** ตั้งแต่ commit ที่รวม X/Y เป็นแพ็กเก็ตเดียว (ลด cursor หน่วงตอนขยับพร้อมคลิก) เมาส์ไร้สายส่งการเคลื่อนที่แบบรวมแกน ต้อง flash **ทั้งเมาส์และดองเกิล** จาก build เดียวกัน ดองเกิลใหม่ใช้กับเมาส์ firmware เก่าได้ แต่เมาส์ใหม่กับดองเกิลเก่า cursor จะไม่ขยับ

ดองเกิลแบบไม่มี LED ยังรับระดับแบตจากเมาส์ตามปกติ แค่ไม่มีไฟแสดง ขา D0–D2 จึงว่าง

## 6. ค่าที่ปรับได้บ่อย

| อยากเปลี่ยน | แก้ที่ |
|---|---|
| CPI | `cpi = <400>;` ใน `ivymouse_hw.dtsi` |
| แกนเคอร์เซอร์กลับทิศ | `INPUT_TRANSFORM_Y_INVERT` ใน `ivymouse_mouse.overlay` / `ivymouse_usb.overlay` |
| ความเร็ว SPI | `spi-max-frequency` (สายยาวให้ลดเป็น 2000000) |
| โหมดเซนเซอร์ | `CONFIG_PAW3395_LL_OP_MODE_*` ใน `ivymouse_mouse.conf` |
| ปุ่ม | `config/ivymouse.keymap` (ลำดับปุ่มตรงกับ `input-gpios` ใน `ivymouse_hw.dtsi`) |
| address วิทยุ | `ivymouse_esb.dtsi` (ถ้ามีเมาส์หลายชุดอยู่ใกล้กัน ให้แต่ละชุดใช้ address ต่างกัน) |

## 6.1 ไฟสถานะแบตเมาส์ที่ดองเกิล

เมาส์ส่งระดับแบตไปที่ดองเกิล **2 ครั้งเท่านั้น**: ครั้งแรกประมาณ 3 วินาทีหลังเปิดเมาส์ และอีกครั้งเมื่อแบตลดต่ำกว่า 20%
(การแจ้งเตือนแบตต่ำจะกลับมาทำงานอีกครั้งหลังชาร์จจนเกิน 25%) ระหว่างนั้นเมาส์จะวัดแบตทุก 3 นาที (`CONFIG_IVYMOUSE_BATT_SAMPLE_INTERVAL_S=180`)

| ระดับแบต | ไฟที่ดองเกิล |
|---|---|
| 50% ขึ้นไป | เขียวค้าง 2 วินาที |
| 20–49% | เหลืองค้าง 2 วินาที |
| ต่ำกว่า 20% | แดงกะพริบ 5 ครั้ง |
| ดองเกิลเพิ่งเสียบ USB | น้ำเงินกะพริบสั้นๆ 1 ครั้ง (ไว้เช็กว่าต่อ LED ถูก) |

ต่อ LED RGB ที่ดองเกิล: R → D0, G → D1, B → D2 แต่ละสีต้องคั่นด้วยตัวต้านทานประมาณ 330Ω
- **LED แบบ common cathode** (ขายาวต่อ GND): ใช้ค่าในไฟล์ได้เลย
- **LED แบบ common anode** (ขายาวต่อ 3V3): เปลี่ยน `GPIO_ACTIVE_HIGH` เป็น `GPIO_ACTIVE_LOW` ทั้ง 3 บรรทัดใน `ivymouse_dongle.overlay`

ปรับเกณฑ์แบตต่ำได้ที่ `CONFIG_IVYMOUSE_BATT_LOW_PCT` (ต้องตั้งค่าเดียวกันทั้งใน `ivymouse_mouse.conf` และ `ivymouse_dongle.conf`)

## 7. แก้ปัญหา

- **เคอร์เซอร์ไม่ขยับเลย (ไร้สาย):** ทดสอบ `ivymouse_usb.uf2` บนเมาส์ก่อน ถ้าแบบมีสายใช้ได้ แปลว่าฮาร์ดแวร์ปกติ
  ให้ flash `settings_reset` ลงทั้งสองตัวแล้ว flash ใหม่ และเช็กว่าเมาส์กับดองเกิลถูก build จาก commit เดียวกัน
- **เคอร์เซอร์กระตุกหรือขาดเป็นช่วง:** ย้ายดองเกิลให้ใกล้เมาส์ขึ้น หรือใช้สายต่อ USB ให้ดองเกิลอยู่บนโต๊ะ
  (พอร์ต USB 3.0 และ Wi-Fi 2.4 GHz รบกวนสัญญาณได้)
- **ปุ่มติดค้างหรือหลุด:** ดองเกิลมีระบบ auto-heal ตำแหน่งปุ่มให้อยู่แล้ว ถ้ายังเกิดบ่อยให้แก้เรื่องระยะ/สัญญาณเหมือนข้อบน
- **ไฟแบตที่ดองเกิลไม่ขึ้น:** ถ้าตอนเสียบดองเกิลไฟน้ำเงินก็ไม่กะพริบ ให้เช็กการต่อ LED และชนิด common anode/cathode ถ้าไฟน้ำเงินกะพริบแต่ไม่ขึ้นสีแบตหลังเปิดเมาส์ ให้เช็กว่าบอร์ดเมาส์วัดแบตผ่าน P0.31 เหมือน XIAO แท้

## 8. Build บนเครื่องตัวเอง (ไม่บังคับ)

GitHub Actions พอสำหรับการใช้งานทั่วไป ถ้าจะ build เองให้ทำตาม
[ZMK local toolchain](https://zmk.dev/docs/development/local-toolchain/setup) แล้วรัน `west init -l config && west update`
ในโฟลเดอร์ repo นี้ จากนั้นสั่ง:

```
west build -s zmk/app -d build/mouse  -b xiao_ble//zmk -- -DSHIELD=ivymouse_mouse  -DZMK_CONFIG=%CD%/config -DZMK_EXTRA_MODULES=%CD%
west build -s zmk/app -d build/dongle -b xiao_ble//zmk -- -DSHIELD=ivymouse_dongle -DZMK_CONFIG=%CD%/config -DZMK_EXTRA_MODULES=%CD%
```

(บน macOS/Linux ใช้ `$(pwd)` แทน `%CD%`) ไฟล์ที่ได้จะอยู่ที่ `build/<ชื่อ>/zephyr/zmk.uf2`
