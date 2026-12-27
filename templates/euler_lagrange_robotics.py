"""Derive planar rigid-body dynamics and test an upright pendulum model."""

import argparse
import json
from dataclasses import dataclass

import numpy as np
import sympy as sp


@dataclass
class Dynamics:
    mass: sp.Matrix
    coriolis: sp.Matrix
    gravity: sp.Matrix


def manipulator_terms(q, dq, kinetic, potential):
    """Extract M, C and G from the Euler–Lagrange residual."""
    n = len(q)
    ddq = sp.Matrix(sp.symbols(f"ddq:{n}", real=True))
    lagrangian = kinetic - potential
    momentum = sp.Matrix([sp.diff(lagrangian, speed) for speed in dq])
    residual = (
        momentum.jacobian(q) * dq
        + momentum.jacobian(dq) * ddq
        - sp.Matrix([sp.diff(lagrangian, coordinate) for coordinate in q])
    ).applyfunc(sp.simplify)
    mass = residual.jacobian(ddq)
    gravity = residual.subs(dict.fromkeys([*dq, *ddq], 0))
    # Christoffel convention gives the velocity force as C @ dq.
    coriolis = sp.Matrix(
        n, n,
        lambda i, j: sp.simplify(sum(
            (sp.diff(mass[i, j], q[k]) + sp.diff(mass[i, k], q[j])
             - sp.diff(mass[j, k], q[i])) * dq[k] / 2
            for k in range(n)
        )),
    )
    return Dynamics(mass, coriolis, gravity)


def pendulum_model():
    """Return x, torque, symbolic dynamics, state derivative and energy."""
    theta, omega, torque = sp.symbols("theta omega tau", real=True)
    mass, length, g = sp.symbols("m l g", positive=True)
    damping = sp.Symbol("b", nonnegative=True)
    q, dq = sp.Matrix([theta]), sp.Matrix([omega])
    kinetic = mass * length**2 * omega**2 / 2
    potential = mass * g * length * (1 - sp.cos(theta))
    terms = manipulator_terms(q, dq, kinetic, potential)
    rayleigh = damping * omega**2 / 2
    rhs = torque - sp.diff(rayleigh, omega) - terms.gravity[0]
    state = sp.Matrix([theta, omega])
    derivative = sp.Matrix([omega, rhs / terms.mass[0, 0]])
    return state, torque, terms, derivative, kinetic + potential


def planar_arm_model():
    """Return coordinates, rates, and dynamics for a vertical-plane 2R arm."""
    q = sp.Matrix(sp.symbols("q1 q2", real=True))
    dq = sp.Matrix(sp.symbols("dq1 dq2", real=True))
    m1, m2, l1, r1, r2, i1, i2, g = sp.symbols(
        "m1 m2 l1 r1 r2 I1 I2 g", positive=True
    )
    q1, q2 = q

    def radial(angle):
        return sp.Matrix([sp.sin(angle), -sp.cos(angle)])

    com1 = r1 * radial(q1)
    com2 = l1 * radial(q1) + r2 * radial(q1 + q2)
    v1, v2 = com1.jacobian(q) * dq, com2.jacobian(q) * dq
    kinetic = (
        m1 * v1.dot(v1) + m2 * v2.dot(v2)
        + i1 * dq[0]**2 + i2 * (dq[0] + dq[1])**2
    ) / 2
    potential = g * (m1 * com1[1] + m2 * com2[1])
    return q, dq, manipulator_terms(q, dq, kinetic, potential)


def linearize_upright(state, torque, derivative):
    """Return exact Jacobians at theta=pi, omega=0, tau=0."""
    equilibrium = {state[0]: sp.pi, state[1]: 0, torque: 0}
    return (
        derivative.jacobian(state).subs(equilibrium),
        derivative.jacobian(sp.Matrix([torque])).subs(equilibrium),
    )


def rk4_step(rhs, state, dt):
    k1 = rhs(state)
    k2 = rhs(state + dt * k1 / 2)
    k3 = rhs(state + dt * k2 / 2)
    k4 = rhs(state + dt * k3)
    return state + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6


def self_test(pendulum, arm_q, arm_terms, a, b):
    state, torque, terms, derivative, energy = pendulum
    # Prove SPD using the trailing principal minor and det(M).
    # A downward quadratic in cos(q2) has its minimum at an endpoint.
    cosine = sp.Dummy("cos_q2", real=True)
    determinant = sp.Poly(arm_terms.mass.det().subs(sp.cos(arm_q[1]), cosine), cosine)
    endpoints = [sp.expand(determinant.eval(value)) for value in (-1, 1)]
    trailing_minor = arm_terms.mass[1, 1]
    symmetric = (arm_terms.mass - arm_terms.mass.T).applyfunc(sp.simplify).is_zero_matrix
    spd = (
        terms.mass[0].is_positive is True
        and symmetric
        and not (trailing_minor.free_symbols & set(arm_q))
        and trailing_minor.is_positive is True
        and determinant.degree() == 2
        and not (determinant.free_symbols & set(arm_q))
        and determinant.LC().is_negative is True
        and all(endpoint.is_positive is True for endpoint in endpoints)
    )

    values = {"m": 1.2, "l": 0.7, "g": 9.81, "b": 0}
    parameters = (derivative.free_symbols | energy.free_symbols) - {*state, torque}
    substitutions = {symbol: values[symbol.name] for symbol in parameters}
    conservative = derivative.subs(substitutions).subs(torque, 0)
    velocity = sp.lambdify(tuple(state), conservative, "numpy")
    evaluate_energy = sp.lambdify(tuple(state), energy.subs(substitutions), "numpy")

    def rhs(z):
        return velocity(*z).ravel()

    trajectory_state = np.array([1.2, 0.3])
    initial_energy = evaluate_energy(*trajectory_state)
    drift = 0.0
    for _ in range(2000):
        trajectory_state = rk4_step(rhs, trajectory_state, 0.01)
        current_energy = evaluate_energy(*trajectory_state)
        if not np.isfinite(current_energy):
            drift = float("inf")
            break
        drift = max(drift, abs(current_energy - initial_energy))

    rank = sp.Matrix.hstack(b, a * b).rank()
    passed = spd and drift < 1e-4 and rank == 2
    print(json.dumps({
        "self_test": "PASS" if passed else "FAIL",
        "mass_spd": spd,
        "max_energy_drift_j": drift if np.isfinite(drift) else None,
        "upright_controllability_rank": rank,
    }))
    return 0 if passed else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true", help="Check dynamics and print JSON.")
    args = parser.parse_args()
    pendulum = pendulum_model()
    arm_q, _, arm_terms = planar_arm_model()
    state, torque, terms, derivative, _ = pendulum
    a, b = linearize_upright(state, torque, derivative)
    if args.self_test:
        return self_test(pendulum, arm_q, arm_terms, a, b)
    print(f"Pendulum state derivative = {derivative}")
    for name, model in (("Pendulum", terms), ("2R arm", arm_terms)):
        print(f"{name} M = {model.mass}\nC = {model.coriolis}\nG = {model.gravity}")
    print(f"Upright A = {a}\nUpright B = {b}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
