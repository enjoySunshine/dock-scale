/*
 * Planck.js
 *
 * Copyright (c) Erin Catto, Ali Shakiba
 *
 * This source code is licensed under the MIT license found in the
 * LICENSE file in the root directory of this source tree.
 */

import { World } from "../dynamics/World";
import { Body } from "../dynamics/Body";
import { Contact } from "../dynamics/Contact";

// A scale plate is typically an edge/chain segment, so register the contact
// dispatchers for every shape that can rest on it. Like the other Collide*
// modules, importing them registers the contact types as a side effect, which
// tree-shaken entry points (for example the test runner) otherwise omit.
import "../collision/shape/CollidePolygon";
import "../collision/shape/CollideCircle";
import "../collision/shape/CollideCirclePolygon";
import "../collision/shape/CollideEdgePolygon";
import "../collision/shape/CollideEdgeCircle";

/**
 * A static scale plate and the contact-force reading measured on it.
 *
 * The plate is an ordinary static {@link Body} (for example an
 * {@link EdgeShape} spanning the weighing surface). It is serialized with the
 * world like any other body and carries no extra fields.
 *
 * The reading only counts contacts that press directly against this plate.
 * Boxes resting on another dynamic body are counted through that body's own
 * contact with the plate, while bodies that do not touch the plate (for
 * example a hovering box) contribute nothing.
 *
 * The reading is a force, not a raw impulse: the normal contact impulse
 * accumulated during a step is divided by the step duration, so the settled
 * reading does not change when the time step is doubled. Contacts keep their
 * last solved impulse while a body is asleep, so a resting box keeps reporting
 * its weight after it falls asleep.
 */
export class Weighbridge {
  /** @internal */ readonly m_world: World;
  /** @internal */ readonly m_plate: Body;
  /** @internal */ m_dt: number;
  /** @internal */ m_impulse: number;

  constructor(world: World, plate: Body, dt?: number) {
    this.m_world = world;
    this.m_plate = plate;
    this.m_dt = typeof dt === "number" ? dt : 0;
    this.m_impulse = 0;
  }

  /** The static body that acts as the weighing surface. */
  getPlate(): Body {
    return this.m_plate;
  }

  /** The step duration (seconds) used to turn impulse into force. */
  getDt(): number {
    return this.m_dt;
  }

  /**
   * Advance the world one step and return the plate reading (force) for that
   * step. Equivalent to {@link World.step} followed by {@link getReading}.
   */
  step(dt: number, velocityIterations?: number, positionIterations?: number): number {
    if (velocityIterations === undefined) {
      this.m_world.step(dt);
    } else {
      this.m_world.step(dt, velocityIterations, positionIterations);
    }
    this.m_dt = dt;
    this.m_impulse = Weighbridge.collectImpulse(this.m_world, this.m_plate);
    return this.getReading();
  }

  /**
   * Total normal force currently pressing on the plate.
   *
   * Reads the retained impulse of every touching contact with the plate and
   * divides it by the last step duration. Returns 0 before any step has run or
   * when nothing touches the plate.
   */
  getReading(dt?: number): number {
    const step = typeof dt === "number" ? dt : this.m_dt;
    if (!step) {
      return 0;
    }
    return this.m_impulse / step;
  }

  /**
   * Refresh the retained plate impulse without stepping the world, for example
   * after a saved world has been loaded. Returns the new reading.
   */
  update(dt?: number): number {
    if (typeof dt === "number") {
      this.m_dt = dt;
    }
    this.m_impulse = Weighbridge.collectImpulse(this.m_world, this.m_plate);
    return this.getReading();
  }

  /**
   * Sum the normal impulses of all touching contacts against the plate.
   *
   * @internal
   */
  static collectImpulse(world: World, plate: Body): number {
    let impulse = 0;
    for (let contact: Contact | null = world.getContactList(); contact; contact = contact.getNext()) {
      if (!contact.isTouching()) {
        continue;
      }
      const fixtureA = contact.getFixtureA();
      const fixtureB = contact.getFixtureB();
      if (fixtureA.getBody() !== plate && fixtureB.getBody() !== plate) {
        continue;
      }
      // v_points retains the last solved velocity constraint impulses,
      // including while a touching body is asleep.
      for (let p = 0; p < contact.v_pointCount; p++) {
        impulse += contact.v_points[p].normalImpulse;
      }
    }
    return impulse;
  }
}
