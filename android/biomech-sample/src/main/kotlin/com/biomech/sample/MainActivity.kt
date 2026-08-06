package com.biomech.sample

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue

class MainActivity : ComponentActivity() {
    private val vm: SampleViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContent {
            MaterialTheme {
                Surface {
                    val ui by vm.ui.collectAsState()
                    SampleScreen(ui = ui, vm = vm)
                }
            }
        }
    }

    // Default background policy: pause active simulation when not in the foreground.
    override fun onPause() {
        super.onPause()
        if (isFinishing.not()) vm.onAppPause()
    }

    override fun onResume() {
        super.onResume()
        vm.onAppResume()
    }
}
