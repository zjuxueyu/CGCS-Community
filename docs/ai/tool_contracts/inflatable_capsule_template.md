# Inflatable Capsule Template

使用 `template.create_inflatable_capsule` 创建建筑用半胶囊型充气膜结构。该工具默认 `halfCapsule=true`，生成落地半胶囊膜面，不是封闭飞艇胶囊；底边用自动平面封底参与充气内压，边界默认锚固。

AI 的职责：

- 根据工程尺寸给出 `length`、`radius`，必要时给出 `cylinderLength`。
- 默认 `meshDensity=fine`，工具会自动把膜三角单元数量控制在约 10000 个左右。也可以直接给 `targetMembraneElementCount`，或显式给 `axialDivisions`、`capDivisions`、`circumferentialDivisions`。
- 球面端部默认采用 K6 型网格：每个端部按 6 个主扇区展开，第 i 道帽环使用 `6*i` 个半环分段，端部网格比径向肋环形扇分更均匀，并且默认让圆柱半环分段与 K6 边界平滑衔接。
- 覆盖稳定索默认使用 type1 线单元，工具按 `cableForce/EA` 换算初应变。默认 `continuousCables=true`，即一根覆盖索建成一个连续多节点 type1 索单元；需要逐段非连续 type1 索时设 `continuousCables=false`。
- 覆盖稳定索默认使用单一、干净的“地面到地面”布置：每根索从半胶囊一侧底边地面节点出发，沿膜面节点路径跨过顶部，到另一侧底边地面节点结束。
- 默认 `includeHoopCables=true`，这里表示跨向开口覆盖索，不是闭合圆环。半胶囊模式下不要默认生成纵向索或螺旋索；保持 `includeLongitudinalCables=false`、`includeHelicalCables=false`，避免索在膜面上绕行。
- 覆盖稳定索默认使用 `geodesicCables=true`，并用 `alignMeshToCables=true` 尽量调整网格，使索路径与膜网格共节点。

常用参数：

- 膜：`membraneE`、`membraneThickness`、`membranePoissonRatio`、`membraneDensity`
- 充气：`createInflationLoad`、`pressureMode`、`initialGaugePressure`、`pressureUnit`、`externalPressure`、`gasTemperature`
- 网格：`targetMembraneElementCount`、`meshDensity`、`axialDivisions`、`capDivisions`、`circumferentialDivisions`
- 覆盖索：`includeHoopCables`、`continuousCables`、`geodesicCables`、`hoopCableEvery`、`cableForce`、`cableE`、`cableA`

```json
{
  "tool": "template.create_inflatable_capsule",
  "parameters": {
    "name": "工程半胶囊型充气膜",
    "halfCapsule": true,
    "length": 30,
    "radius": 4,
    "meshDensity": "fine",
    "targetMembraneElementCount": 10000,
    "initialGaugePressure": 300,
    "pressureUnit": "Pa",
    "includeHoopCables": true,
    "includeLongitudinalCables": false,
    "includeHelicalCables": false,
    "continuousCables": true,
    "geodesicCables": true,
    "hoopCableEvery": 5,
    "cableForce": 6000
  }
}
```
