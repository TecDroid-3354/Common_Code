package frc.tecdroid3354.utils.controlProfiles

import kotlin.math.pow

/**
 * Wrapper for a univariate polynomial of any degree.
 * Instantiating directly throws an [IllegalArgumentException] if parameters are invalid.
 *
 * @param degree The polynomial degree (e.g. degree = 3 -> x^3 + x^2 + x^1 + x^0)
 * @param coefficients The list of coefficients from higher to lower degree. Must contain [degree] + 1 elements.
 */
class UnivariatePolynomial(
    val degree: Int,
    vararg val coefficients: Double
) {
    init {
        require(degree >= 0) {
            "At Polynomial Initialization: Degree must be non-negative."
        }
        require(coefficients.size == degree + 1) {
            "At Polynomial Initialization: Degree $degree requires exactly ${degree + 1} coefficients."
        }
    }

    /** Takes the input parameter of the polynomial and evaluates using Horner's Method */
    fun evaluate(x: Double): Double {
        return coefficients.fold(0.0) { acc, coeff -> acc * x + coeff }
    }
}

/**
 * Wrapper for a bivariate polynomial of any degree.
 * Instantiating directly throws an [IllegalArgumentException] if parameters are invalid.
 *
 * @param degree The maximum total degree of the polynomial. (e.g. degree = 2 -> c5y^2 + c4xy + c3x^2 + c2y + c1x + c0)
 * @param coefficients The list of coefficients from higher to lower degree. The required size is (degree + 1) * (degree + 2) / 2.
 */
class BivariatePolynomial(
    val degree: Int,
    vararg val coefficients: Double
) {
    init {
        require(degree >= 0) {
            "At Polynomial Initialization: Degree must be non-negative."
        }
        val expectedSize = (degree + 1) * (degree + 2) / 2
        require(coefficients.size == expectedSize) {
            "At Polynomial Initialization: Degree $degree requires exactly $expectedSize coefficients."
        }
    }

    /** Evaluates the polynomial. */
    fun evaluate(x: Double, y: Double): Double {
        var result = 0.0
        var index = 0

        // Loop from highest total order down to 0
        for (order in degree downTo 0) {
            // Loop y's power from highest to lowest to map c5 -> c4 -> c3, etc.
            for (yPower in order downTo 0) {
                val xPower = order - yPower
                result += coefficients[index] * x.pow(xPower) * y.pow(yPower)
                index++
            }
        }
        return result
    }
}
