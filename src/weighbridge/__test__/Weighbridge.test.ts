/* eslint-disable @typescript-eslint/no-unused-expressions */
import { describe, it, expect } from "vitest";

import { Vec2 } from "../../common/Vec2";
import { EdgeShape } from "../../collision/shape/EdgeShape";
import { BoxShape } from "../../collision/shape/BoxShape";
import { CircleShape } from "../../collision/shape/CircleShape";
import { World } from "../../dynamics/World";
import { Weighbridge } from "../Weighbridge";
import { Serializer } from "../../serializer/index";
import schema from "../../serializer/schema.json";
import Ajv from "ajv";

const EPS = 1e-9;

/** A static edge plate from (-4, 0) to (4, 0), gravity 10 downward. */
function createScale(dt = 1 / 60): { world: World; plate: Weighbridge } {
  const world = new World(new Vec2(0, -10));
  const ground = world.createBody({ type: "static" });
  ground.createFixture({ shape: new EdgeShape(new Vec2(-4, 0), new Vec2(4, 0)) });
  const plate = new Weighbridge(world, ground, dt);
  return { world, plate };
}

function dynamicBodies(world: World) {
  const bodies = [];
  for (let b = world.getBodyList(); b; b = b.getNext()) {
    if (b.isDynamic()) bodies.push(b);
  }
  return bodies;
}

/** Step until every dynamic body is asleep for a few consecutive steps. */
function settle(world: World, plate: Weighbridge, dt = 1 / 60, maxSteps = 2000): number {
  const bodies = dynamicBodies(world);
  let reading = 0;
  let stable = 0;
  for (let i = 0; i < maxSteps; i++) {
    reading = plate.step(dt);
    if (bodies.every((b) => !b.isAwake())) {
      if (++stable >= 3) break;
    } else {
      stable = 0;
    }
  }
  return reading;
}

describe("Weighbridge", function (): void {
  it("reads the weight of a resting box", function (): void {
    const { world, plate } = createScale();
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, 0.5) });
    box.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1, friction: 0.5 });

    const reading = settle(world, plate);

    expect(box.getMass()).to.equal(0.36);
    expect(box.getPosition().y).to.be.closeTo(0.3166666666666667, EPS);
    expect(box.isAwake()).to.be.false;
    expect(reading).to.be.closeTo(3.6, EPS);
    // weight = mass * gravity
    expect(reading).to.be.closeTo(box.getMass() * 10, EPS);
  });

  it("includes an extra downward force applied every step", function (): void {
    const { world, plate } = createScale();
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, 0.5) });
    box.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1, friction: 0.5 });

    let reading = 0;
    for (let i = 0; i < 3000; i++) {
      box.applyForce(new Vec2(0, -2), box.getPosition());
      reading = plate.step(1 / 60);
    }

    expect(box.getPosition().y).to.be.closeTo(0.315, EPS);
    // The box stays awake because the force is applied every step.
    expect(box.isAwake()).to.be.true;
    expect(reading).to.be.closeTo(5.6, EPS);
  });

  it("scales with the body mass", function (): void {
    const { world, plate } = createScale();
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, 0.5) });
    box.createFixture({ shape: new BoxShape(0.3, 0.3), density: 2, friction: 0.5 });

    const reading = settle(world, plate);

    expect(box.getMass()).to.equal(0.72);
    expect(box.getPosition().y).to.be.closeTo(0.3166666666666667, EPS);
    expect(reading).to.be.closeTo(7.2, EPS);
  });

  it("reads the weight of a resting circle", function (): void {
    const { world, plate } = createScale();
    const circle = world.createBody({ type: "dynamic", position: new Vec2(0, 1) });
    circle.createFixture({ shape: new CircleShape(0.25), density: 1, friction: 0.3 });

    const reading = settle(world, plate);

    expect(circle.getMass()).to.be.closeTo(0.1963495408493621, EPS);
    expect(circle.getPosition().y).to.be.closeTo(0.2549998452574951, EPS);
    expect(reading).to.be.closeTo(1.96349540849362, EPS);
  });

  it("reads the combined weight of two stacked boxes", function (): void {
    const { world, plate } = createScale();
    const lower = world.createBody({ type: "dynamic", position: new Vec2(0, 0.4) });
    lower.createFixture({ shape: new BoxShape(0.4, 0.3), density: 1, friction: 0.6 });
    const upper = world.createBody({ type: "dynamic", position: new Vec2(0, 1.2) });
    upper.createFixture({ shape: new BoxShape(0.2, 0.2), density: 1, friction: 0.6 });

    const reading = settle(world, plate);

    expect(lower.getMass() + upper.getMass()).to.be.closeTo(0.64, EPS);
    expect(lower.getPosition().y).to.be.closeTo(0.3148552867415245, EPS);
    expect(upper.getPosition().y).to.be.closeTo(0.8296304368337206, EPS);
    expect(reading).to.be.closeTo(6.399999999998511, 1e-9);
    expect(reading).to.be.closeTo((lower.getMass() + upper.getMass()) * 10, 1e-9);
  });

  it("ignores a hovering body that never touches the plate", function (): void {
    const { world, plate } = createScale();
    const hover = world.createBody({ type: "dynamic", position: new Vec2(0, 3), gravityScale: 0 });
    hover.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1 });

    let reading = 0;
    for (let i = 0; i < 120; i++) {
      reading = plate.step(1 / 60);
    }

    expect(hover.getPosition().y).to.equal(3);
    expect(reading).to.equal(0);
  });

  it("keeps the same settled reading when the time step changes", function (): void {
    const { world, plate } = createScale();
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, 0.5) });
    box.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1, friction: 0.5 });

    const reading = settle(world, plate, 1 / 30);

    expect(box.getPosition().y).to.be.closeTo(0.3149765561829977, EPS);
    expect(box.getMass()).to.equal(0.36);
    // Impulse doubles with a doubled step, force (impulse / dt) must not.
    expect(reading).to.be.closeTo(3.6, EPS);
  });

  it("keeps each scenario's reading independent", function (): void {
    const single = createScale();
    const box = single.world.createBody({ type: "dynamic", position: new Vec2(0, 0.5) });
    box.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1, friction: 0.5 });
    const singleReading = settle(single.world, single.plate);

    const heavy = createScale();
    const dense = heavy.world.createBody({ type: "dynamic", position: new Vec2(0, 0.5) });
    dense.createFixture({ shape: new BoxShape(0.3, 0.3), density: 2, friction: 0.5 });
    const heavyReading = settle(heavy.world, heavy.plate);

    const hovering = createScale();
    const hover = hovering.world.createBody({
      type: "dynamic",
      position: new Vec2(0, 3),
      gravityScale: 0,
    });
    hover.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1 });
    let hoverReading = 0;
    for (let i = 0; i < 120; i++) hoverReading = hovering.plate.step(1 / 60);

    expect(singleReading).to.be.closeTo(3.6, EPS);
    expect(heavyReading).to.be.closeTo(7.2, EPS);
    expect(hoverReading).to.equal(0);
  });

  it("only counts contact pressing on this plate", function (): void {
    // A second static floor outside the plate: the box lands there, not on
    // the plate, so the plate must read zero.
    const world = new World(new Vec2(0, -10));
    const plateBody = world.createBody({ type: "static" });
    plateBody.createFixture({ shape: new EdgeShape(new Vec2(-4, 0), new Vec2(4, 0)) });
    const plate = new Weighbridge(world, plateBody, 1 / 60);

    const otherFloor = world.createBody({ type: "static" });
    otherFloor.createFixture({ shape: new EdgeShape(new Vec2(10, 0), new Vec2(14, 0)) });

    const box = world.createBody({ type: "dynamic", position: new Vec2(12, 0.5) });
    box.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1, friction: 0.5 });

    let reading = 0;
    for (let i = 0; i < 200; i++) reading = plate.step(1 / 60);

    expect(box.isAwake()).to.be.false;
    expect(reading).to.equal(0);
  });

  it("survives saving and loading without extra fields and keeps reading", function (): void {
    const { world, plate } = createScale();
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, 0.5) });
    box.createFixture({ shape: new BoxShape(0.3, 0.3), density: 1, friction: 0.5 });
    settle(world, plate);

    const json = Serializer.toJson(world);

    // The existing manifest format check must accept the plate manifest.
    const validate = new Ajv().compile(schema);
    expect(validate(json)).to.equal(true);

    // Neither the plate nor the box carries extra notes.
    const plateEntry = json.find((entry: any) => entry.type === "static");
    const boxEntry = json.find((entry: any) => entry.type === "dynamic");
    expect(Object.keys(plateEntry).sort()).to.deep.equal([
      "angle",
      "angularVelocity",
      "bullet",
      "fixedRotation",
      "fixtures",
      "linearVelocity",
      "position",
      "type",
    ]);
    expect(Object.keys(boxEntry)).to.not.include("userData");

    const restored = Serializer.fromJson(json);

    // Re-serializing the loaded world yields the same manifest.
    expect(Serializer.toJson(restored)).to.deep.equal(json);

    let plateBody = null;
    let dynamic = null;
    for (let b = restored.getBodyList(); b; b = b.getNext()) {
      if (b.isStatic()) plateBody = b;
      if (b.isDynamic()) dynamic = b;
    }
    const restoredPlate = new Weighbridge(restored, plateBody!, 1 / 60);
    const reading = restoredPlate.step(1 / 60);

    expect(dynamic!.getMass()).to.equal(0.36);
    expect(reading).to.be.closeTo(3.6, EPS);
  });
});
