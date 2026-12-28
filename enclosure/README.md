This snap-to-close enclosure was designed using Fusion 360 and optimized for printing using PLA filament on a Creality Ender V3 KE printer.

## Print Settings

I used the default settings in Creality Print for PLA-CR printing with a 0.4mm head and 0.2mm resolution. These settings were used for all three parts.

For other printers, here's what that amounts to:

| Parameter | Description |
|---|---|
| Filament Type    | Standard PLA |
| Print Resolution | 0.2 mm |
| Brim             | None |
| Supports         | None - enable if Pushbutton insert doesn't fit well |
| Infill           | Slicer Default (15%?) |

## Assembly

> [!WARNING]
> Check U8 before connecting the [SparkFun PRT-13854](https://www.sparkfun.com/lithium-ion-battery-850mah.html). The [battery specification, section 3.4](https://cdn.sparkfun.com/datasheets/Prototyping/850mah-en-1.0ver.pdf#page=4) limits charging to 4.20 V.
> Earlier parts lists specified `MCP73831T-4ADI/OT` (4.40 V, marked `KHxx`). **Do not charge this battery with that part.**
> The revised parts lists specify `MCP73831T-2ACI/OT` (4.20 V, marked `KDxx`). If the fitted part is unclear, verify it against the [Microchip package markings](https://ww1.microchip.com/downloads/en/DeviceDoc/MCP73831-Family-Data-Sheet-DS20001984H.pdf#page=19) and assembly records before use.

Two M2.5 brass inserts must be installed in the bottom half of the enclosure. M2.5 x 6 screws secure the PCB to the bottom enclosure.

| Quantity | Part Name | MFR Part Number | 
|---|---|---|
| 1 | Tempo BT V2 Board | NA |
| 1 | 3.7V 850mAh LiPo Battery | [13854](https://www.digikey.com/en/products/detail/sparkfun-electronics/13854/6605201) |
| 2 | Heat-Set Insert: M2.5-0.45 Thread Size | [1GNL7](https://www.grainger.com/product/Heat-Set-Insert-M2-5-0-45-1GNL7?searchQuery=1GNL7&searchBar=true) |
| 2 | Machine screw: M2.5x0.45 Thread Size, 5 mm | [1-mpp-2.5-5](https://www.grainger.com/product/Machine-Screw-M2-5x0-45-Thread-856Z30) |
| 1 | Enclosure Shell Bottom, PLA | Enclosure-Bottom.step |
| 1 | Enclosure Shell, Top, PLA | Enclosure-Top.step |
| 1 | Pushbutton Insert, PLA | Pushbutton.step |
