const fs = require("node:fs");
const path = require("node:path");
const os = require("node:os");
const loadEngine = require(path.join(os.tmpdir(), "iot-r07-occt-review", "package", "dist", "occt-import-js.js"));

async function main() {
  const [input, output] = process.argv.slice(2);
  const engine = await loadEngine();
  const document = engine.ReadStepFile(fs.readFileSync(input), {
    linearUnit: "millimeter",
    linearDeflectionType: "absolute_value",
    linearDeflection: 0.035,
    angularDeflection: 0.2,
  });
  if (!document.success || document.meshes.length === 0) {
    throw new Error("STEP yielded no CAD solids");
  }
  const summary = document.meshes.map((mesh, index) => {
    const positions = mesh.attributes.position.array;
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < positions.length; i++) {
      const axis = i % 3;
      min[axis] = Math.min(min[axis], positions[i]);
      max[axis] = Math.max(max[axis], positions[i]);
    }
    return { index, name: mesh.name, min, max, color: mesh.color, triangles: mesh.index.array.length / 3 };
  });
  fs.writeFileSync(output, JSON.stringify(document));
  fs.writeFileSync(output.replace(/\.json$/, ".summary.json"), JSON.stringify(summary, null, 2));
  console.log(JSON.stringify({ meshes: summary.length, triangles: summary.reduce((n, m) => n + m.triangles, 0), output }));
}

main().catch((error) => {
  console.error(error.message);
  process.exitCode = 1;
});
