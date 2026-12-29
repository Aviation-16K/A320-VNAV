# ✈️ A320-family Custom FMGC VNAV (FlightGear)
**Created by Aviation_16K**

🌐 **Official Download & Guide Page:** [https://github.io](https://github.io)

## 🛠️ How to Install
1. Download `custom_vnav.nas` and put it into `A320-family/Nasal/custom_vnav.nas`.
2. Open `A320-family/A320-main.xml`, scroll to the bottom inside `<nasal>...</nasal>`, and add:
```xml
<custom_vnav>
    <file>Aircraft/A320-family/Nasal/custom_vnav.nas</file>
</custom_vnav>
```
3. *(Recommended)* Open `A320-family/Nasal/FMGC/flightplan.nas` around line 895 and change `if (!runwayInfo) {` to `if (runwayInfo == nil) {`.
